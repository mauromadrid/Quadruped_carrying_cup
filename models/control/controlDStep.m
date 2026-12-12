function [cmd, diag, s] = controlDStep(s, t, est, mission, fh, bref, post, P)
%CONTROLDSTEP One 1 kHz step of the decoupled baseline controller D.
%   s     state from controlDInit / the previous step
%   t     time (s); est RobotStateBus; mission MissionCmdBus;
%   fh    FootholdPlanBus (swing timing and targets); bref BodyRefBus;
%   post  PostureRefBus; P controlDParams.
%   A leg swings while fh.t_liftoff <= t < fh.t_touchdown.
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
    s.init = true;
end

cmd = P.tpl.cmd;
diag = P.tpl.diag;
q_des = post.q_nom(:);
kp = zeros(18, 1); kd = zeros(18, 1); tau = zeros(18, 1); qd_des = zeros(18, 1);

% --- schedule and foot targets --------------------------------------------
swing = false(4, 1);
pB = zeros(3, 4);
for i = 1:4
    swing(i) = brefOk && t >= fh.t_liftoff(i) && t < fh.t_touchdown(i);
    if swing(i) && ~s.swing(i)
        s.p_lo(:, i) = est.p_feet(:, i);
        s.p_tgt(:, i) = fh.p_touchdown(:, i);
    elseif ~swing(i) && s.swing(i)
        % Anchor at the planned ground height, not where the foot is now: a
        % late foot would otherwise be held in the air for the whole stance.
        s.p_st(:, i) = [est.p_feet(1:2, i); min(est.p_feet(3, i), fh.p_touchdown(3, i) - P.td_preload)];
    end
    if swing(i)
        T = max(fh.t_touchdown(i) - fh.t_liftoff(i), 1e-3);
        u = min(max((t - fh.t_liftoff(i)) / T, 0), 1);
        % The target follows the planner until P.u_freeze, then holds, so the
        % foot does not chase a late foothold update into the ground.
        if u < P.u_freeze
            s.p_tgt(:, i) = fh.p_touchdown(:, i);
        end
        % Horizontal motion starts after the foot is unloaded (P.u_xy(1)) and
        % ends above the target (P.u_xy(2)): no drag at liftoff, no sideways
        % speed at touchdown (both made the feet slip at 1 to 3 m/s).
        bz = minJerk(u);
        bxy = minJerk((u - P.u_xy(1)) / (P.u_xy(2) - P.u_xy(1)));
        d = s.p_tgt(:, i) - s.p_lo(:, i);
        pW = s.p_lo(:, i) + [d(1:2) * bxy; d(3) * bz];
        pW(3) = pW(3) - P.td_depth * bz + fh.apex_h(i) * 64 * u^3 * (1 - u)^3;   % aim slightly below the ground so a lagging foot still lands on time
        pB(:, i) = R' * (pW - est.p_WB);
    else
        pB(:, i) = Rref' * (s.p_st(:, i) - pRef);
    end
end
s.swing = swing;

% --- virtual-model body wrench, distributed on the stance feet -------------
v = est.v_WB;
wW = R * est.w_B;
F = P.mass * [0; 0; P.g] + P.Kp_pos .* (pRef - est.p_WB) + P.Kd_pos .* (vRef - v);
eR = rotErr(Rref * R');
Tq = R * (P.Kp_rot .* (R' * eR)) + R * (P.Kd_rot .* (wRef - est.w_B));
A = zeros(6, 12);
for i = 1:4
    if ~swing(i)
        r = est.p_feet(:, i) - est.com_W;
        A(:, 3*i-2:3*i) = [eye(3); skew(r)];
    end
end
f = (A' * A + P.alpha * eye(12)) \ (A' * [F; Tq]);
fric = zeros(4, 1);
for i = 1:4
    fi = f(3*i-2:3*i);
    if swing(i)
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
    if swing(i)
        kp(jj) = P.kp_swing; kd(jj) = P.kd_swing;
    else
        kp(jj) = P.kp_stance; kd(jj) = P.kd_stance;
        Ji = legJac(qi, i);
        tau(jj) = -Ji' * (R' * f(jj));
        % joint speed that keeps the foot still while the body follows its
        % reference, so the stance damping does not drag the foot
        vFootB = -Rref' * (vRef + cross(Rref * wRef, s.p_st(:, i) - pRef));
        qd_des(jj) = (Ji' * Ji + 1e-6 * eye(3)) \ (Ji' * vFootB);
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