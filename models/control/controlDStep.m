function [cmd, diag, s] = controlDStep(s, t, est, mission, fh, bref, post, P, fMpc)
%CONTROLDSTEP One TS_CTRL step of the decoupled baseline controller D.
%   s     state from controlDInit / the previous step
%   t     time (s); est RobotStateBus; mission MissionCmdBus;
%   fh    FootholdPlanBus (swing timing and targets); bref BodyRefBus;
%   post  PostureRefBus; P controlDParams.
%   With fMpc [3x4] (MPC foot forces, W) this is controller W's step
%   (controlWStep): the stance forces come from forceQp instead of D's
%   least-squares distribution; P = controlWParams, s from controlWInit.
%   A leg swings while fh.t_liftoff <= t < fh.t_touchdown. With P.td_wait > 0
%   it carries load only once est.contact reports the ground.
%#codegen
R = quatToR(est.q_WB);
% Until the first planning output arrives (rate transition), hold the
% measured pose: a zero reference would pull the feet up to the body.
brefOk = norm(bref.q_now) > 0.5;
pRef = est.p_WB; vRef = zeros(3, 1); wRef = zeros(3, 1); Rref = R;
if brefOk
    pRef = bref.p_now; vRef = bref.v_now; wRef = bref.w_now; Rref = quatToR(bref.q_now);
end
if ~s.init
    s.p_st = est.p_feet;
    s.p_lo = est.p_feet;
    s.p_tgt = est.p_feet;
    s.init = true;
end

cmd = P.tpl.cmd;
diag = P.tpl.diag;
q_des = post.q_nom(:);
kp = zeros(18, 1); kd = zeros(18, 1); tau = zeros(18, 1); qd_des = zeros(18, 1);

% --- schedule and foot targets --------------------------------------------
swing = false(4, 1);
air = false(4, 1);          % swinging, or still above the ground after the planned touchdown
pB = zeros(3, 4);
vSw = zeros(3, 4);
fastDn = false(4, 1);       % short (trot) swing onto a lower tread
resume = false(4, 1);
for i = 1:4
    swing(i) = brefOk && t >= fh.t_liftoff(i) && t < fh.t_touchdown(i);
    % A late foot pushes with 40 to 50 N only, the contact flag needs 60 N: it stood
    % for 60 ms without being loaded, and the body fell to that side (S17 down, 300 N).
    onGround = est.contact(i) || est.contact_prob(i) >= P.td_prob;
    if onGround
        s.t_ok(i) = t;
    end
    lost = P.td_lost > 0 && t - s.t_ok(i) > P.td_lost;      % stood, but has no ground under it any more
    if s.early(i) && lost && swing(i)
        % It only brushed a board, or slid off it: on with the swing. The foot used
        % to hang in the air until its planned landing, then got the full standing
        % force there and hit the ground with 1300 to 3200 N.
        s.early(i) = false;
        s.swing(i) = true;
        resume(i) = true;
    end
    if ~swing(i)
        s.early(i) = false;
    elseif P.td_high > 0 && ~s.early(i) && s.swing(i) && est.contact(i) ...
            && t > (fh.t_liftoff(i) + fh.t_touchdown(i)) / 2 ...
            && est.p_feet(3, i) > s.p_tgt(3, i) + P.td_high && abs(s.p_tgt(3, i) - s.p_lo(3, i)) < P.td_flat
        % Ground higher than the plan (a board nobody saw): the foot kept pushing
        % toward its target below the surface and threw the body up by 4 cm.
        s.early(i) = true;
    end
    swing(i) = swing(i) && ~s.early(i);
    if swing(i) && ~s.swing(i)
        s.p_lo(:, i) = est.p_feet(:, i);
        s.p_tgt(:, i) = fh.p_touchdown(:, i);
    elseif ~swing(i) && s.swing(i)
        if s.early(i)
            s.p_st(:, i) = est.p_feet(:, i) - [0; 0; P.td_preload];
            s.t_st(i) = t;
        elseif P.td_wait > 0 && ~onGround
            s.wait(i) = true;
            s.t_wait(i) = t;
            s.p_wait(:, i) = est.p_feet(:, i);
        else
            % Anchor at the planned ground height, not where the foot is now: a
            % late foot would otherwise be held in the air for the whole stance.
            s.p_st(:, i) = [est.p_feet(1:2, i); min(est.p_feet(3, i), fh.p_touchdown(3, i) - P.td_preload)];
            s.t_st(i) = t;
        end
    end
    if s.wait(i) && (swing(i) || onGround || t - s.t_wait(i) >= P.td_wait)
        % Late foot on the ground (or given up on): stance starts here. The
        % plan (fh) already shows this leg's next step, so use the target kept.
        s.wait(i) = false;
        s.t_ok(i) = 1e9;                     % no ground found: not looked for again before the next contact
        if onGround, s.t_ok(i) = t; end
        s.p_st(:, i) = [est.p_feet(1:2, i); min(est.p_feet(3, i), s.p_tgt(3, i) - P.td_preload)];
        s.t_st(i) = t;
    end
    if ~swing(i) && ~s.wait(i) && lost && t - s.t_st(i) > P.td_lost
        % A standing foot without ground (off the edge of a board): lower it
        % until it stands again, without load.
        s.wait(i) = true;
        s.lost(i) = true;
        s.t_wait(i) = t;
        s.p_wait(:, i) = est.p_feet(:, i);
        s.p_tgt(3, i) = min([s.p_tgt(3, i), s.p_st(3, i) + P.td_preload, est.p_feet(3, i)]);
    end
    s.lost(i) = s.lost(i) && s.wait(i);
    if swing(i)
        T = max(fh.t_touchdown(i) - fh.t_liftoff(i), 1e-3);
        u = min(max((t - fh.t_liftoff(i)) / T, 0), 1);
        % The target follows the planner until P.u_freeze, then holds, so the
        % foot does not chase a late foothold update into the ground.
        % An update onto another tread level is ignored once the swing has started:
        % a target moved back from the next tread to the one below sent the foot
        % into the nosing corner it was passing over (rolled over on S17).
        if u < P.u_freeze && (~P.lock_level || abs(fh.p_touchdown(3, i) - s.p_tgt(3, i)) < P.step_dz)
            s.p_tgt(:, i) = fh.p_touchdown(:, i);
        end
        Ps = P; ap = fh.apex_h(i);
        if T < P.fast_T
            fastDn(i) = s.p_tgt(3, i) - s.p_lo(3, i) < -P.step_dz;
            % fast swings (trot): step-up and step-down shapes from offline searches
            Ps.u_up = P.u_up_fast; Ps.u_xy_up = P.u_xy_up_fast;
            Ps.u_dn = P.u_dn_fast; Ps.u_xy_dn = P.u_xy_dn_fast; Ps.clear_dn = P.clear_dn_fast;
            if s.p_tgt(3, i) - s.p_lo(3, i) > P.step_dz
                ap = min(ap, P.apex_up_fast);
            end
        end
        pW = swingPoint(s.p_lo(:, i), s.p_tgt(:, i), u, ap, Ps);
        % swing foot velocity feedforward (finite difference of the path), so
        % the PD does not lag the fast mid-swing motion and then overshoot
        du = min(0.01, 1 - u);
        if du > 1e-6
            vW = (swingPoint(s.p_lo(:, i), s.p_tgt(:, i), u + du, ap, Ps) - pW) / (du * T);
        else
            vW = zeros(3, 1);
        end
        if resume(i)
            s.off(:, i) = est.p_feet(:, i) - pW;
            s.t_off(i) = t;
        end
        fo = 1 - (t - s.t_off(i)) / P.t_resume;
        if fo > 0                            % back to the path from where the foot was held up
            pW = pW + fo * s.off(:, i);
            vW = vW - s.off(:, i) / P.t_resume;
        end
        vSw(:, i) = R' * (vW - est.v_WB - cross(R * est.w_B, pW - est.p_WB));
        pB(:, i) = R' * (pW - est.p_WB);
    elseif s.wait(i)
        % late foot: down from where it is until it touches, and back toward its
        % foothold at P.v_back at most. Pulled back at once, the feet landed at
        % 1.2 m/s; not at all, a foot stayed 3 to 7 cm past its foothold and
        % stepped off the side of the stairs (S17 up, 200 N). Further away than
        % P.back_max, or short of it, the foot is left there: moved on instead,
        % the feet of a pushed descent made it fall (S17 down, 300 N).
        vz = P.td_vz;
        dxy = zeros(2, 1); vxy = zeros(2, 1);
        way = s.p_tgt(1:2, i) - s.p_lo(1:2, i); nw = norm(way);
        if P.v_back > 0 && ~s.lost(i) && nw > 1e-2
            past = way' * (s.p_wait(1:2, i) - s.p_tgt(1:2, i)) / nw;     % m beyond the foothold along the swing
            if past > 1e-3 && past < P.back_max
                back = P.v_back * (t - s.t_wait(i));
                if back < past, vxy = -P.v_back * way / nw; end
                dxy = -min(back, past) * way / nw;
            end
        end
        pW = [s.p_wait(1:2, i) + dxy; s.p_tgt(3, i) - P.td_depth - vz * (t - s.t_wait(i))];
        if s.lost(i) && s.p_wait(3, i) - P.v_lost * (t - s.t_wait(i)) > pW(3)
            vz = P.v_lost;
            pW(3) = s.p_wait(3, i) - vz * (t - s.t_wait(i));
        end
        vSw(:, i) = R' * ([vxy; -vz] - est.v_WB - cross(R * est.w_B, pW - est.p_WB));
        pB(:, i) = R' * (pW - est.p_WB);
    else
        if P.stance_meas
            pB(:, i) = R' * (s.p_st(:, i) - est.p_WB);
        else
            pB(:, i) = Rref' * (s.p_st(:, i) - pRef);
        end
    end
end
swingPrev = s.swing;
s.swing = swing;
air = swing | s.wait;

% --- virtual-model body wrench, distributed on the stance feet -------------
v = est.v_WB;
wW = R * est.w_B;
F = P.mass * [0; 0; P.g] + P.Kp_pos .* (pRef - est.p_WB) + P.Kd_pos .* (vRef - v);
eR = rotErr(Rref * R');
Tq = R * (P.Kp_rot .* (R' * eR)) + R * (P.Kd_rot .* (wRef - est.w_B));
A = zeros(6, 12);
for i = 1:4
    if ~air(i)
        r = est.p_feet(:, i) - est.com_W;
        A(:, 3*i-2:3*i) = [eye(3); skew(r)];
    end
end
if nargin < 9
    f = (A' * A + P.alpha * eye(12)) \ (A' * [F; Tq]);
else
    % controller W: force QP tracking the MPC forces plus a pose PD wrench,
    % with friction cones and joint torque limits
    Qp = P.qp;
    Tsw = fh.t_touchdown(:) - fh.t_liftoff(:);    % s, swing times (0: no step planned)
    half = abs(fh.t_liftoff(1) - fh.t_liftoff(2));        % s, from one diagonal pair's liftoff to the other's
    if all(Tsw(1:2) > 1e-3 & Tsw(1:2) < P.fast_T) && abs(half - Tsw(1)) < Qp.t_pause
        % trot on the flat: one pair lifts as the other lands (on stairs 50 ms on four feet, planningParams P.trot_st)
        Qp.Kd_pos = Qp.Kd_pos_trot;
    end
    rF = est.p_feet - est.com_W;
    Aw = zeros(6, 12); JtR = zeros(3, 3, 4);
    for i = 1:4
        Aw(:, 3*i-2:3*i) = [eye(3); skew(rF(:, i))];
        JtR(:, :, i) = legJac(est.q(3*i-2:3*i), i)' * R';
    end
    stance = ~air;
    fM = fMpc .* repmat(double(stance'), 3, 1);
    Fpd = Qp.Kp_pos .* (pRef - est.p_WB) + Qp.Kd_pos .* (vRef - v);
    if P.k_leg > 0
        % A standing leg close to its full length: the position control gives up the part that
        % pulls the body away from that foot and pulls it back. Without this it overrode the
        % leg length limit of the MPC (700 N against 350 N asked for) and the knee reached its stop.
        for i = 1:4
            if stance(i) && est.contact(i)
                rh = R * legGeom(i);
                dl = est.p_feet(:, i) - est.p_WB - rh; len = norm(dl); nd = dl / max(len, 0.1);
                dlen = -nd' * (v + cross(wW, rh));                       % m/s, the leg gets longer
                ahead = min(max(fh.t_liftoff(i) - t, 0), P.t_leg);       % s, no further than its liftoff
                if fh.t_liftoff(i) <= t, ahead = P.t_leg; end            % (next step not planned yet)
                ex = len + ahead * max(dlen, 0) - P.leg_max;
                if ex > 0
                    away = max(-nd' * Fpd, 0);
                    Fpd = Fpd + (min(ex / 0.02, 1) * away + min(P.k_leg * ex, P.f_leg)) * nd;
                end
            end
        end
    end
    Tpd = R * (Qp.Kp_rot .* (R' * eR)) + R * (Qp.Kd_rot .* (wRef - est.w_B));
    if P.keep_wrench && any(stance)
        % The whole planned body force, also the share of a foot that has just
        % lifted (the MPC learns of it up to 30 ms late): the standing feet take
        % it over. Dropping it cost 150 N and 34 N m of roll for 10 ms.
        wDes = Aw * fMpc(:) + [Fpd; Tpd];
    else
        wDes = Aw * fM(:) + [Fpd; Tpd];
    end
    if ~any(fM(3, :) > 0)
        wDes = [F; Tq];                  % no MPC forces yet (first steps): D's wrench
    end
    if P.tau_mu > 0
        % Friction limit learned from slipping: a loaded foot that slides cannot
        % carry the share of sideways force it was asked for.
        s.mu = s.mu + (Qp.mu - s.mu) * P.dt / P.tau_mu;
        for i = 1:4
            ff = s.f_qp(:, i);
            if stance(i) && est.contact(i) && t - s.t_st(i) > 0.03 && ff(3) > 100 && norm(est.v_feet(1:2, i)) > P.v_slide
                s.mu = max(min(s.mu, 0.9 * norm(ff(1:2)) / ff(3)), P.mu_min);
            end
        end
        Qp.mu = s.mu;
    end
    fzCap = Qp.fz_max * ones(4, 1);
    if P.load_rate > 0 && sum(stance) == 4
        % crawl: one foot at a time takes or gives up its load. Not in a trot,
        % where two feet switch together and the other two cannot hold the body.
        Tr = Qp.fz_max / P.load_rate;
        landed = t - s.t_st < Tr;
        leaving = fh.t_liftoff(:) > t & fh.t_liftoff(:) - t < Tr;
        for i = 1:4
            if landed(i) && sum(landed) == 1
                fzCap(i) = min(fzCap(i), P.load_rate * (t - s.t_st(i) + P.dt));
            end
            if leaving(i) && sum(leaving) == 1
                fzCap(i) = min(fzCap(i), P.load_rate * (fh.t_liftoff(i) - t));
            end
        end
    end
    [fq, qinfo, s.iA_qp] = forceQp(wDes, fM, rF, stance, JtR, s.iA_qp, Qp, fzCap, s.f_qp .* repmat(double(stance'), 3, 1));
    s.f_qp = fq;
    f = fq(:);
    diag.qp_status = qinfo.status;
    diag.qp_solve_time = qinfo.solve_time;
end
fric = zeros(4, 1);
for i = 1:4
    fi = f(3*i-2:3*i);
    if air(i)
        fi = zeros(3, 1);
    end
    fi(3) = min(max(fi(3), 0), P.fz_max);
    ft = norm(fi(1:2));
    if ft > P.mu * fi(3)
        fi(1:2) = fi(1:2) * (P.mu * fi(3) / ft);
    end
    if fi(3) > 1
        fric(i) = min(ft, P.mu * fi(3)) / (P.mu * fi(3));
    end
    f(3*i-2:3*i) = fi;
end

% --- legs: IK targets + J' f -------------------------------------------------
for i = 1:4
    jj = 3*i-2:3*i;
    qi = est.q(jj);
    q_des(jj) = legIK(pB(:, i), i);
    if air(i)
        kp(jj) = P.kp_swing; kd(jj) = P.kd_swing;
        if s.p_tgt(3, i) - s.p_lo(3, i) < -P.step_dz
            kd(jj) = P.kd_swing_dn;
        end
        Ji = legJac(qi, i);
        qd_des(jj) = P.k_vff_swing * ((Ji' * Ji + 1e-6 * eye(3)) \ (Ji' * vSw(:, i)));
        if fastDn(i) && P.k_q3_dn > 0
            % keep the calf off its straight stop: a shorter leg target, and no
            % speed target into the stop (the foot path ignores the joint limit)
            q_des(jj) = legIK(pB(:, i), i, P.q3_dn_fast);
            qd_des(jj(3)) = min(qd_des(jj(3)), P.k_q3_dn * max(P.q3_dn_fast - qi(3), 0));
        end
        % inertia feedforward (rotor armature + leg links, diagonal) and joint
        % damping: with PD alone the thigh lagged 0.2 rad mid-swing, then
        % overshot and the foot landed 5 to 8 cm past the foothold
        if swingPrev(i)
            qdd = (qd_des(jj) - s.qd_sw(jj)) / P.dt;
            tau(jj) = P.k_aff_swing * (P.I_leg .* qdd) + P.b_leg .* qd_des(jj);
        end
        s.qd_sw(jj) = qd_des(jj);
    else
        kp(jj) = P.kp_stance; kd(jj) = P.kd_stance;
        Ji = legJac(qi, i);
        tau(jj) = -Ji' * (R' * f(jj));
        % joint speed that keeps the foot still while the body follows its
        % reference, so the stance damping does not drag the foot
        vFootB = -Rref' * (vRef + cross(Rref * wRef, s.p_st(:, i) - pRef));
        if P.stance_meas
            vFootB = -R' * (est.v_WB + cross(R * est.w_B, s.p_st(:, i) - est.p_WB));
        end
        qd_des(jj) = (Ji' * Ji + 1e-6 * eye(3)) \ (Ji' * vFootB);
    end
    if P.lim.on && (air(i) || ~est.contact(i))
        % explicit joint speed and angle limits (legLimit), for the torque that
        % the feedforward and the joint PD give together
        pd = kp(jj) .* (q_des(jj) - qi) + kd(jj) .* (qd_des(jj) - est.qd(jj));
        tau(jj) = legLimit(tau(jj) + pd, qi, est.qd(jj), R' * [0; 0; P.g], i, P.lim) - pd;
    end
end
% --- arm: posture hold, gravity feedforward --------------------------------
kp(13:18) = P.kp_arm; kd(13:18) = P.kd_arm;
tau(13:18) = P.tau_arm;

cmd.tau_ff = tau;
cmd.q_des = q_des;
cmd.qd_des = qd_des;
cmd.kp = kp;
cmd.kd = kd;
cmd.damping_mode = mission.estop;
diag.friction_ratio = fric;
diag.task_err_base = [pRef - est.p_WB; eR];
diag.healthy = true;
end

function pW = swingPoint(pLo, pTgt, u, apex, P)
%SWINGPOINT World swing foot position at swing phase u.
    % Horizontal motion starts after the foot is unloaded (P.u_xy(1)) and
    % ends above the target (P.u_xy(2)): no drag at liftoff, no sideways
    % speed at touchdown (both made the feet slip at 1 to 3 m/s).
    d = pTgt - pLo;
    % Steps (stairs): up = rise first, then move; down = move first, then
    % lower, so the foot clears the nosing it passes.
    if d(3) > P.step_dz
        bz = minJerk(u / P.u_up);
        bxy = minJerk((u - P.u_xy_up(1)) / (P.u_xy_up(2) - P.u_xy_up(1)));
    elseif d(3) < -P.step_dz
        bz = minJerk((u - P.u_dn) / (1 - P.u_dn));
        bxy = minJerk((u - P.u_xy_dn(1)) / (P.u_xy_dn(2) - P.u_xy_dn(1)));
    else
        bz = minJerk(u);
        bxy = minJerk((u - P.u_xy(1)) / (P.u_xy(2) - P.u_xy(1)));
    end
    pW = pLo + [d(1:2) * bxy; d(3) * bz];
    if d(3) < -P.step_dz
        % step down: lift clear first and keep the clearance while moving
        % (the bell-shaped apex is still low early on: toes dragged on the
        % tread and feet landed 15 cm short or slid past the nosing)
        lift = minJerk(u / P.u_lift_dn);
        pW(3) = pW(3) - P.td_depth * bz + P.clear_dn * lift * (1 - bz);
    else
        pW(3) = pW(3) - P.td_depth * bz + apex * 64 * u^3 * (1 - u)^3;   % aim slightly below the ground so a lagging foot still lands on time
    end
end

function b = minJerk(u)
u = min(max(u, 0), 1);
b = u^3 * (10 - 15 * u + 6 * u^2);
end

function S = skew(r)
S = [0 -r(3) r(2); r(3) 0 -r(1); -r(2) r(1) 0];
end

function e = rotErr(Re)
% Axis-angle vector of the rotation Re (small-angle safe).
c = (trace(Re) - 1) / 2;
c = min(max(c, -1), 1);
th = acos(c);
w = [Re(3, 2) - Re(2, 3); Re(1, 3) - Re(3, 1); Re(2, 1) - Re(1, 2)] / 2;
if th < 1e-6
    e = w;
else
    e = w * th / sin(th);
end
end