function [gait, fh, body, ee, post, s] = planningStep(s, t, est, mission, stairs, P, ball, objects)
%PLANNINGSTEP One 50 Hz step of planning: gait clock, Raibert footholds,
%   body reference toward mission.goal_pose, nominal posture.
%   Terrain comes from the perceived stair model (stairs, StairModelBus;
%   SCN-07, never ground truth): footholds move to the safe part of their
%   tread (stairTerrain), touchdown and body heights follow the steps and the
%   body pitches with the slope under the feet. No stairs: flat ground at
%   the height of the feet at the start.
%   Swing of leg i: fh.t_liftoff(i) <= t < fh.t_touchdown(i) (absolute times).
%   Body reference: [x y] moves toward the goal at most at the gait's vmax
%   (times speed_scale) only in mode WALK; height ramps to h_stand above the
%   ground; yaw turns toward goal yaw.
%#codegen
dt = P.dt;
yawMeas = atan2(2 * (est.q_WB(1) * est.q_WB(4) + est.q_WB(2) * est.q_WB(3)), ...
    1 - 2 * (est.q_WB(3)^2 + est.q_WB(4)^2));
if ~s.init
    s.p_ref = est.p_WB(:);
    s.yaw = yawMeas;
    s.z0 = mean(est.p_feet(3, :)) - P.r_foot;   % ground under the start: flat ground until stairs are seen
    s.init = true;
end
% an impossible stair model is dropped and the last good one kept (the detector
% once gave one step far below the top landing: a foot aimed 0.85 m down, fall)
standing = est.contact(:) & ~(t >= s.t_lo & t < s.t_td);
[stairs, s.guard] = stairGuard(s.guard, stairs, est.p_feet, standing, P);

if ~stairs.detected && nnz(standing) >= 2
    % the estimated height creeps up while trotting (3 cm in 5 s) and uneven ground is not
    % at the starting height: aimed at the old height, the feet hit the ground early and
    % hard and the water spilled (trot with the cup on the EKF, flat: margin 0.62 to -0.64)
    zs = est.p_feet(3, :)' - P.r_foot;
    s.z0 = s.z0 + (sum(zs(standing)) / nnz(standing) - s.z0) * min(dt / P.tau_z0, 1);
end

if mission.gait == GaitType.LEARNED
    % controller L's policy moves the legs: the plan stands, and its body reference comes along
    % with the body (P.follow behind it), so that controller W can take over anywhere
    d = est.p_WB(1:2) - s.p_ref(1:2); nd = norm(d);
    if nd > P.follow(1), s.p_ref(1:2) = s.p_ref(1:2) + (1 - P.follow(1) / nd) * d(:); end
    ey = atan2(sin(yawMeas - s.yaw), cos(yawMeas - s.yaw));
    s.yaw = s.yaw + ey - min(max(ey, -P.follow(2)), P.follow(2));
end

% --- gait selection ----------------------------------------------------------
want = 0;
if mission.gait == GaitType.TROT
    want = 1;
elseif mission.gait == GaitType.CRAWL
    want = 2;
end
if mission.ee_task == EeTask.CARRY_CUP && ~s.cup.ready
    want = 0;                               % stand until the cup is in its carry position
end
% table tennis returns: a wide stance, so that the body can shift further for a ball
returning = nargin > 6 && mission.mode == MissionMode.TABLE_TENNIS && mission.strike_enable && mission.target_zone >= 0;
if returning
    P.p_nom(2, :) = P.p_nom(2, :) + sign(P.p_nom(2, :)) * P.ret.wide;
    P.p_nom(1, :) = P.p_nom(1, :) + [1 1 -1 -1] * P.ret.long;
    away = P.quick.on && (s.side.at ~= 0 || s.side.step || norm(s.shift) > 0.03);      % beside its place or leaning: no steps in place
    [want, s.st] = readyStance(s.st, t, want, ball.tracking || away, est, P.p_nom, P.ret);
    Rf = playFrame(P.table); nyT = Rf(1:2, 2);
    s.side = returnSide(s.side, t, ball, mission.goal_pose, P.ret, P.table, P.ball);
    pSide = mission.goal_pose(1:2) + nyT * s.side.goal;          % where the base shall be
    if P.quick.on && s.side.goal == 0, pSide = mission.goal_pose(1:2) + nyT * s.side.at; end     % the body goes back with the feet, not before them
    tol = 0.03; if s.gait == 1, tol = 0.01; end
    if P.quick.on
        % one quick step: each diagonal pair swings once to its place beside pSide, then the robot stands
        if s.side.step && s.gait == 1 && t > s.t0 + P.quick.period - 0.5 * dt, s.side.step = false; s.t_lo(:) = P.never; s.t_td(:) = P.never; end   % no second round: the next swings were already set for now
        if ~s.side.step && s.gait == 0 && abs(s.side.goal - s.side.at) > 0.02 && ...
                (s.side.goal ~= 0 || (norm(s.shift) < 0.02 && norm(s.shift_v) < 0.05))     % back only once the body is over its feet
            s.side.step = true; s.side.at = s.side.goal;
        end
        if s.side.step, want = 1; end
    elseif norm(pSide - s.p_ref(1:2)) > tol || norm(s.v_ref(1:2)) > 0.1
        want = 1;
    end
else
    s.side.goal = 0; s.side.t_hit = 0; s.side.step = false; s.side.at = 0; pSide = s.p_ref(1:2); nyT = zeros(2, 1);
end
if want ~= s.gait
    % the crawl stops only with all feet down: stopped with a foot in the air, the body moved back
    % to the middle over three feet and the late foot's landing jolted the legs (43 % of a joint's limit)
    if s.gait == 0 || (want == 0 && s.gait ~= 2) || ~anySwing(s, t)
        s.gait = want;
        s.t0 = t + P.t_start;
        if s.side.step, s.t0 = t + dt; end
        s.ph = 0;
        if want == 2 && firstRear(est, mission, stairs) > P.first_far
            s.ph = 0.5;
        end
        if want == 2
            s.t0 = t + P.crawl.t_start;     % let the body shift over the first support triangle
        end
    end
end
% Going down stairs: slower swings (P.crawl_down; with the cup P.crawl_cup).
% Only down: the climb uses the faster P.crawl (a 1.8 s cycle fell going down),
% with the cup P.crawl_cup_up (the 1.8 s cycle spilled in the mission).
cup = mission.ee_task == EeTask.CARRY_CUP;
Gu = P.crawl;
if cup, Gu = P.crawl_cup_up; end
slow = stairs.detected && ...
    (mission.goal_pose(1:2) - s.p_ref(1:2))' * stairs.direction(:) < -0.2;
Gd = P.crawl_down;
if cup, Gd = P.crawl_cup; end
if s.gait == 1
    % trot on stairs: longer cycle (P.trot_st), the gait phase kept. At 0.5 s the
    % knees reached 16 rad/s and the stance feet hit the friction limit while the
    % body stalled and pitched back (S17 up, seed 4). s.slow: stairs timing on
    st = stairs.detected;
    if st ~= s.slow
        if t >= s.t0
            Go = P.trot; Gn = P.trot_st;
            if s.slow, Go = P.trot_st; Gn = P.trot; end
            s.t0 = t - (t - s.t0) / Go.period * Gn.period;
        end
        s.slow = st;
    end
elseif slow && ~s.slow
    if s.gait == 2 && t >= s.t0             % already crawling: keep the gait phase
        tau = (t - s.t0) / Gu.period;
        ph = tau + Gu.off(:) + s.ph;
        if all(ph - floor(ph) < Gd.duty)    % no foot in the air or about to lift
            s.t0 = t - tau * Gd.period;
            s.slow = true;
        end
    else
        s.slow = true;
    end
elseif s.gait == 0
    s.slow = slow;
end
if s.gait == 1
    G = P.trot;
    if s.slow, G = P.trot_st; elseif s.side.step, G = P.quick.gait; end
elseif s.slow
    G = Gd;
else
    G = Gu;
end
walking = s.gait > 0;

% Crawl down: the next foot lifts only once the body gets over the other three feet. The
% clock lifted it anyway: with the body 9 cm behind its shift the front left foot never
% took load, and the robot tipped over it (mission, S17 down with the cup, EKF seed 4).
% Meanwhile the gait clock and the path stand still, the body shift goes on.
held = false;
if anySwing(s, t) || s.gait ~= 2
    s.t_held = 0;
elseif s.slow && t >= s.t0 && P.hold_max > 0 && s.t_held < P.hold_max
    [tn, j] = min(s.t_lo + 1e6 * (s.t_lo <= t));        % (not the foot that has just landed)
    if tn - t <= P.hold_lead && stepMargin(est, j, P.hold_tc) < P.hold_margin
        held = true;
        s.t_held = s.t_held + dt;
        s.t0 = s.t0 + dt;
    end
end

% --- per-leg schedule ----------------------------------------------------------
phase = zeros(4, 1);
for i = 1:4
    inSwing = t >= s.t_lo(i) && t < s.t_td(i);
    if walking && t >= s.t0
        tau = (t - s.t0) / G.period + G.off(i) + s.ph;
        ph = tau - floor(tau);
        phase(i) = ph;
        if ph < G.duty
            s.t_lo(i) = t + (G.duty - ph) * G.period;
            s.t_td(i) = s.t_lo(i) + (1 - G.duty) * G.period;
        else
            s.t_lo(i) = t - (ph - G.duty) * G.period;
            s.t_td(i) = t + (1 - ph) * G.period;
        end
    elseif walking
        % gait starts at t0: the first liftoff of each leg
        ph = G.off(i) + s.ph; ph = ph - floor(ph);
        dl = G.duty - ph;
        if dl <= 0
            dl = 0;
        end
        s.t_lo(i) = s.t0 + dl * G.period;
        s.t_td(i) = s.t_lo(i) + (1 - G.duty) * G.period;
    elseif ~inSwing
        s.t_lo(i) = P.never;
        s.t_td(i) = P.never;
    end
end

% --- body reference -------------------------------------------------------------
vmax = 0;
if walking && walkMode(mission.mode)
    vmax = G.vmax;
    % on stairs: one tread per gait cycle, so every leg moves up one step
    % each cycle (a shorter stride left the front feet stuck on a tread)
    if stairs.detected && stairs.n_steps >= 2 && onFlight(s.p_ref(1:2), stairs, P.stair_reach)
        nT = double(stairs.n_steps) - 1;
        vmax = mean(stairs.tread_d(1:nT)) / G.period;
    end
    vmax = vmax * min(max(mission.speed_scale, 0), 1);
end
% trot down: line up the strides on the top landing with its edge. The right
% leading foot left it wherever the gait phase put it, with the tread 5 to 21 cm
% ahead of its hip. At 5 cm the feet were late: the body ran 10 cm ahead of its
% plan, and with the EKF it tipped over (S17 down, seed 23); at 14 cm, still slow, it trailed and stalled (seed 38);
% at 10 cm seeds 0 and 13 still crossed the edge late, trailed 13 cm and the front shins hit the stairs
if s.gait == 1 && vmax > 0 && P.dn_lead > 0 && stairs.detected && stairs.n_steps >= 2 && ...
        (mission.goal_pose(1:2) - s.p_ref(1:2))' * stairs.direction(:) < -0.2
    uS = stairs.direction(:); nS = double(stairs.n_steps);
    Rz = [cos(s.yaw) -sin(s.yaw); sin(s.yaw) cos(s.yaw)];
    pn = P.p_nom(1:2, 3);
    if (Rz * pn)' * uS < 0 && stairZone(est.p_feet(1:2, 3), stairs) == nS
        hip = est.p_WB(1:2) + Rz * pn;
        aT = zoneMid(hip, nS - 1, stairs, P.m_nosing_dn, P.m_riser) + P.aim_dn_back * uS;
        go = (hip - aT)' * uS - P.dn_lead;              % way for the body until the foot should land (m)
        v0 = max(-s.v_ref(1:2)' * uS, 0);
        t1 = s.t_td(3);
        if t >= s.t_lo(3), t1 = t1 + G.period; end      % the swing under way is decided
        if s.t_leave < t1 - 0.5 * G.period || t < s.t0
            % the first touchdown early enough: the way left takes at most P.dn_fast more speed
            s.t_leave = t1;
            for k = 1:12
                if go <= (1 + P.dn_fast) * travel(s.t_leave - t, v0, vmax, P.a_max), break, end
                s.t_leave = s.t_leave + G.period;
            end
        end
        tr = s.t_leave - t;
        if tr > 0.05
            % spread over the time left: slowing first and speeding up after it left no margin,
            % the body came late, the foot stayed up and the robot tipped over (seeds 12, 23, 38)
            dv = (go - travel(tr, v0, vmax, P.a_max)) / tr;
            vmax = vmax + min(max(dv, -P.dn_slow * vmax), P.dn_fast * vmax);
        end
    end
end
% trot up: the same at the bottom. With the first tread only 5 cm ahead of the rear right
% hip (S17 up, seeds 4 and 6) the rear left foot trailed on every tread and its knee, nearly
% straight at liftoff, reached 15.2 rad/s; with 10 to 16 cm it stayed below 12
if s.gait == 1 && vmax > 0 && P.up_lead > 0 && stairs.detected && stairs.n_steps >= 2 && ...
        (mission.goal_pose(1:2) - s.p_ref(1:2))' * stairs.direction(:) > 0.2
    uS = stairs.direction(:); nS = double(stairs.n_steps);
    Rz = [cos(s.yaw) -sin(s.yaw); sin(s.yaw) cos(s.yaw)];
    if (Rz * P.p_nom(1:2, 3))' * uS < 0 && stairZone(est.p_feet(1:2, 3), stairs) == 0
        slope = atan2(mean(stairs.riser_h(1:nS)), max(mean(stairs.tread_d(1:nS - 1)), 0.1));
        hip = est.p_WB(1:2) + Rz * [P.p_nom(1, 3) * cos(slope); P.p_nom(2, 3)];     % body pitched by then
        aT = zoneMid(hip, 1, stairs, P.m_nosing, P.m_riser) - P.aim_short * uS;
        go = (aT - hip)' * uS - P.up_lead;              % way for the body until the foot should land (m)
        v0 = max(s.v_ref(1:2)' * uS, 0);
        t1 = s.t_td(3);
        if t >= s.t_lo(3) && abs(s.t_up - t1) > 0.25 * G.period, t1 = t1 + G.period; end   % keep it until the foot lands
        if s.t_up < t1 - 0.5 * G.period || t < s.t0
            s.t_up = t1;                                % the first one it reaches without hurrying: speeding up for the one before came up short, the foot lost a cycle (seeds 4, 6)
            for k = 1:20
                if go + P.up_res <= travel(s.t_up - t, v0, vmax, P.a_max), break, end
                s.t_up = s.t_up + G.period;
            end
        end
        tr = s.t_up - t;
        if tr > 0.05
            dv = (go - travel(tr, v0, vmax, P.a_max)) / tr;
            vmax = vmax + min(max(dv, -P.up_slow * vmax), P.up_fast * vmax);
        end
    end
end
e = mission.goal_pose(1:2) - s.p_ref(1:2);
vc = P.k_goal * e(:);
nv = norm(vc);
if nv > vmax
    vc = vc * (vmax / max(nv, 1e-9));
end
if s.gait == 1 && stairs.detected && stairs.n_steps >= 1 && nv > 1e-6 && e(:)' * stairs.direction(:) > 0 && ...
        (s.p_ref(1:2) - 0.5 * (stairs.nosing(1:2, 1, 1) + stairs.nosing(1:2, 2, 1)))' * stairs.direction(:) > 0
    % trot up: keep the climbing speed and brake late. Slowing down with the distance to
    % the goal halved the speed just when the rear feet came up; the body stopped there,
    % leaning back over them, slid back and tipped over (S17 up, seeds 1, 3, 4, 6)
    ne = norm(e);
    vc = e(:) / ne * min([vmax, sqrt(2 * P.a_top * ne), P.k_top * ne]);
end
dv = vc - s.v_ref(1:2);
ndv = norm(dv);
if ndv > P.a_max * dt
    dv = dv * (P.a_max * dt / ndv);
end
if returning && (s.gait == 1 || P.quick.on), dv = stepMove(s.v_ref(1:2), pSide - s.p_ref(1:2), P.ret, dt, 1 + (s.side.goal == 0)) - s.v_ref(1:2); end    % side steps to a ball
s.v_ref(1:2) = s.v_ref(1:2) + dv;
if ~held
    s.p_ref(1:2) = s.p_ref(1:2) + s.v_ref(1:2) * dt;
end
goingDown = stairs.detected && s.v_ref(1:2)' * stairs.direction(:) < 0;
if goingDown && s.gait == 1 && P.ref_lead_dn > 0
    % trot down: the reference waits for the body, at most P.ref_lead_dn ahead along
    % the flight. It ran 10 cm ahead, the footholds (from it) went 10 cm further,
    % and the leading calf hit its straight stop every step (S17 down, seed 2)
    uS = stairs.direction(1:2); uS = uS(:) / max(norm(uS), 1e-6);
    lead = -(s.p_ref(1:2) - est.p_WB(1:2))' * uS;
    if lead > P.ref_lead_dn
        s.p_ref(1:2) = s.p_ref(1:2) + (lead - P.ref_lead_dn) * uS;
    end
end
if stairs.detected && s.gait == 1 && P.ref_lead_up > 0 && s.v_ref(1:2)' * stairs.direction(:) > 0
    % trot up: the reference waits for a body that got stuck, instead of running away from it
    uS = stairs.direction(1:2); uS = uS(:) / max(norm(uS), 1e-6);
    lead = (s.p_ref(1:2) - est.p_WB(1:2))' * uS;
    s.p_ref(1:2) = s.p_ref(1:2) - max(lead - P.ref_lead_up, 0) * uS;
end
if stairs.detected && s.gait == 1 && P.ref_side > 0 && s.v_ref(1:2)' * stairs.direction(:) > 0
    % trot up: the reference follows the body sideways, the footholds bring it back. The
    % body swayed 8 to 17 cm to the right; the force that pulled it back to the line acts
    % at the feet, so on two diagonal feet it leaned the body further: roll and sway
    % went together (correlation -0.9), up to 17 deg (S17 up, seeds 1, 2, 6)
    uS = stairs.direction(1:2); uS = uS(:) / max(norm(uS), 1e-6); nL = [-uS(2); uS(1)];
    side = nL' * (est.p_WB(1:2) - s.p_ref(1:2));
    s.p_ref(1:2) = s.p_ref(1:2) + sign(side) * max(abs(side) - P.ref_side, 0) * nL;
end
rollNow = atan2(2 * (est.q_WB(1) * est.q_WB(2) + est.q_WB(3) * est.q_WB(4)), 1 - 2 * (est.q_WB(2)^2 + est.q_WB(3)^2));
s.roll_lp = s.roll_lp + (rollNow - s.roll_lp) * dt / P.tau_roll;
wPush = 0;
catchPush = s.gait == 1 && P.k_push > 0 && ~(stairs.detected && stairs.n_steps >= 1 && onFlight(s.p_ref(1:2), stairs, P.stair_reach));
if catchPush
    % pushed while trotting off the stairs: how much the footholds catch the body (0 to 1).
    % The reference comes along: pulling the body back to it leans it over (as on the climb)
    wPush = min(max((norm(est.v_WB(1:2) - s.v_ref(1:2)) - P.v_push(1)) / (P.v_push(2) - P.v_push(1)), 0), 1);
    if wPush > 0
        d = est.p_WB(1:2) - s.p_ref(1:2); nd = norm(d);
        if nd > P.ref_push
            s.p_ref(1:2) = s.p_ref(1:2) + wPush * (1 - P.ref_push / nd) * d;
        end
    end
elseif s.gait == 1 && P.ref_push_st > 0 && stairs.detected
    % pushed sideways on the flight: the path moves over with the body. Held to the old one, the
    % body came back at 1 m/s and tipped over the other way 1.5 s after the push (300 N)
    eS = [-stairs.direction(2); stairs.direction(1)];
    dS = eS' * (est.p_WB(1:2) - s.p_ref(1:2));
    s.p_ref(1:2) = s.p_ref(1:2) + eS * (dS - min(max(dS, -P.ref_push_st), P.ref_push_st));
end
if s.gait == 1 && P.ref_edge > 0 && stairs.detected && stairs.n_steps >= 1 && onFlight(s.p_ref(1:2), stairs, P.stair_reach)
    % the path itself stays away from the open sides of the stairs: following the body
    % without a limit it went over the edge with it (300 N, 1.5 s after the push)
    % Sides: the widest seen. The lidar sometimes sees only a part (0.65 m of 1.07 m, for
    % 0.1 s); the path then jumped by 21 cm and the body rolled 11 deg (S17 up, EKF, seed 5)
    eW = [-stairs.direction(2); stairs.direction(1)] / max(norm(stairs.direction), 1e-6);
    wA = eW' * stairs.nosing(1:2, 1, 1); wB = eW' * stairs.nosing(1:2, 2, 1);
    w = eW' * s.p_ref(1:2);
    if s.edge_lo > s.edge_hi, s.edge_w = w; end
    s.edge_lo = min(s.edge_lo, min(wA, wB)); s.edge_hi = max(s.edge_hi, max(wA, wB));
    mid = 0.5 * (s.edge_lo + s.edge_hi); lim = max(0.5 * (s.edge_hi - s.edge_lo) - P.ref_edge, 0);
    % never further out than the limit, or than it was if the limit moved in: then it comes back slowly
    hi = max(mid + lim, s.edge_w - P.ref_edge_v * dt); lo = min(mid - lim, s.edge_w + P.ref_edge_v * dt);
    s.edge_w = min(max(w, lo), hi);
    s.p_ref(1:2) = s.p_ref(1:2) + eW * (s.edge_w - w);
end
% ground under the four nominal feet (stair model): body height above their
% mean, pitch a share P.pitch_gain of the slope front to rear (positive =
% nose up). Full slope pitch lifted the front hips out of the front legs' reach.
Rz0 = [cos(s.yaw) -sin(s.yaw); sin(s.yaw) cos(s.yaw)];
zf = zeros(4, 1);
for i = 1:4
    pn = P.p_nom(1:2, i); pn(1) = pn(1) * cos(s.pitch);
    zf(i) = stairTerrain(s.p_ref(1:2) + Rz0 * pn, stairs, P.m_nosing, P.m_riser, 0, s.z0);
end
% going down, the feet land ahead of their nominal spots (one tread per
% cycle): use the lower of nominal and planned ground, else the front legs
% cannot reach the tread below (hip 0.68 m above it, legs 0.70 m long)
if goingDown
    zf = min(zf, s.z_td(:));
    if s.gait == 1 && P.trot_dn_hold
        % trot down: a trailing (upper) foot holds its ground height until it
        % lifts. The body sank at 0.45 m/s while a front foot still stood on the
        % top landing; that leg folded to 0.25 m (S17 down, seeds 2, 3). Not the
        % leading feet: holding those raised the body and the leading legs
        % straightened to the calf stop reaching down (knees 16 to 20 rad/s)
        for i = 1:4
            if ~(t >= s.t_lo(i) && t < s.t_td(i)) && (Rz0 * P.p_nom(1:2, i))' * stairs.direction(:) > 0
                zf(i) = max(zf(i), est.p_feet(3, i) - P.r_foot);
            end
        end
    end
elseif stairs.detected && s.gait >= 1 && P.rise_after_feet
    % going up, the body rises for a front leg only once that foot is on its
    % way up: rising while it still stood a step below straightened the knee
    % fully (joint stop), and the calf then lifted the foot at 117 % of its
    % speed limit (S17, seeds 4, 9, 12)
    for i = 1:2
        if t >= s.t_lo(i) && t < s.t_td(i)
            zf(i) = min(zf(i), s.z_td(i));
        else
            zf(i) = min(zf(i), est.p_feet(3, i) - P.r_foot);
        end
    end
end
lx = mean(P.p_nom(1, 1:2)) - mean(P.p_nom(1, 3:4));
pitchGoal = P.pitch_gain * atan2(mean(zf(1:2)) - mean(zf(3:4)), lx * cos(s.pitch));
if (goingDown || s.gait == 1) && stairs.detected && stairs.n_steps >= 2
    % trotting up too: from the hips' ground ahead the goal reached 45 deg on 31 deg
    % stairs and the body tipped back (S17 up, trot at 0.5 m/s)
    % not steeper than the stairs: with the rear feet still on the landing and
    % the front feet three steps lower the goal was 52 deg nose down. A front
    % foot then swung near hip height, the hip command reached its limit and
    % the foot came down on the edge of the tread it was leaving (S17, seed 18)
    nS = double(stairs.n_steps);
    slope = atan2(mean(stairs.riser_h(1:nS)), max(mean(stairs.tread_d(1:nS - 1)), 0.1));
    pitchGoal = min(max(pitchGoal, -(slope + P.pitch_over)), slope + P.pitch_over);
end
rDn = P.pitch_rate;
if goingDown && s.gait == 2 && cup
    % nose down slowly: a front foot lands on the next tread, and the body has to get over the
    % other three feet for the next step. Both need the load on the rear feet (mission, EKF seed 8)
    rDn = P.pitch_rate_dn;
end
dp = min(max(pitchGoal - s.pitch, -rDn * dt), P.pitch_rate * dt);
s.pitch = s.pitch + dp;
zGoal = mean(zf) + P.h_stand;
if goingDown && [cos(s.yaw) sin(s.yaw)] * stairs.direction(:) > 0
    % walking down backward: the knees point down the flight, and the body sinks
    % while the last foot still waits a step higher, so that shin leans over the
    % step edge. A higher body keeps it clear (metrics.shinContact)
    zGoal = zGoal + P.h_back;
elseif stairs.detected && s.gait >= 1 && s.v_ref(1:2)' * stairs.direction(:) > 0
    % going up: a little lower, so the knees keep their bend with the feet
    % aimed P.aim_short further back
    zGoal = zGoal - P.h_climb;
end
zr = P.z_rate;
if stairs.detected && s.gait == 1
    % trotting up at 0.56 m/s the ground rises 0.34 m/s: at 0.15 m/s the body
    % fell 15 cm below its height by step 4 and tipped back (S17 up, trot)
    zr = P.z_rate_trot;
end
dz = min(max(zGoal - s.p_ref(3), -zr * dt), zr * dt);
s.p_ref(3) = s.p_ref(3) + dz;
s.v_ref(3) = dz / dt;
yawGoal = s.yaw;
if walkMode(mission.mode)
    yawGoal = mission.goal_pose(4);
end
eyaw = atan2(sin(yawGoal - s.yaw), cos(yawGoal - s.yaw));
s.yaw_rate = min(max(eyaw / 0.5, -P.yaw_rate_max), P.yaw_rate_max);
if ~walking
    s.yaw_rate = 0;
end
s.yaw = s.yaw + s.yaw_rate * dt;
Rz = [cos(s.yaw) -sin(s.yaw); sin(s.yaw) cos(s.yaw)];

% scan: standing body-yaw sweep (+-P.scan_yaw, period P.scan_T) fills the
% lidars' side shadows; it fades in and back to zero when the scan ends
if mission.mode == MissionMode.SCAN && ~walking
    s.t_scan = s.t_scan + dt;
    s.scan_amp = min(s.scan_amp + dt / P.scan_ramp, 1);
else
    s.scan_amp = max(s.scan_amp - dt / P.scan_ramp, 0);
    if s.scan_amp == 0, s.t_scan = 0; end
end
w = 2 * pi / P.scan_T;
yawScan = P.scan_yaw * s.scan_amp * sin(w * s.t_scan);
rateScan = P.scan_yaw * s.scan_amp * w * cos(w * s.t_scan);

% crawl: shift the body over the support triangle of the next swing leg
shiftGoal = zeros(2, 1);
comOff = est.com_W(1:2) - est.p_WB(1:2);
if s.gait == 2
    [~, j] = min(s.t_lo - t + 1e6 * (s.t_lo < t & s.t_td < t));
    for i = 1:4
        if t >= s.t_lo(i) && t < s.t_td(i)
            j = i;
        end
    end
    % centroid of the three feet that stay down, from where they really are
    % (Raibert footholds land ahead of p_nom), world frame
    c = shiftCentre(est, j, G.rear_min);
    % aim the centre of mass, not the base, at the centroid: on the stairs the
    % body pitches nose up and the CoM (arm on top) sits behind the base, so
    % the front feet unloaded and one slipped off its tread
    gs = G.shift;
    if P.p_nom(1, j) < 0, gs = G.shift_rear; end
    shiftGoal = gs * (c - s.p_ref(1:2) - comOff);
end
% table tennis, standing: the body leans toward a ball to the side of the arm's reach (FUN-03)
if returning && (s.gait == 0 || s.side.goal ~= 0 || s.side.step)
    s.fore = returnFore(s.fore, ball, pSide, P.ret, P.table);
    nxT = [nyT(2); -nyT(1)];                    % toward the table
    s.lean = returnLean(s.lean, ball, pSide + nxT * s.fore.goal, P.ret, P.table);
    shiftGoal = nyT * s.lean + nxT * s.fore.goal;
else
    s.lean = 0; s.fore.goal = 0; s.fore.on = false;
end
dsh = (shiftGoal - s.shift) * min(dt / G.tau_shift, 1);
% rate limit: with the feet landing on target the goal jumped 15 cm when a
% front foot reached the next tread; the body lagged its reference and the
% stance feet were dragged back off the nosing
if norm(dsh) > P.shift_rate * dt
    dsh = dsh * (P.shift_rate * dt / norm(dsh));
end
if P.shift_w > 0 && (s.gait ~= 1 || returning)
    ws = P.shift_w_stop;                    % standing: back to the middle
    if s.gait == 2, ws = G.shift_w; elseif returning, ws = P.ret.lean_w; end
    [s.shift, s.shift_v] = shiftMove(s.shift, s.shift_v, shiftGoal, ws, dt);
else
    s.shift = s.shift + dsh;
    s.shift_v = zeros(2, 1);
end
pNow = s.p_ref;
pNow(1:2) = pNow(1:2) + s.shift;           % world-frame offset

% --- footholds (Raibert) -----------------------------------------------------------
fh = P.tpl.fh;
fwdBias = 0;
mNos = P.m_nosing;
if stairs.detected
    fwdBias = P.fh_bias * sign(s.v_ref(1:2)' * stairs.direction(:));
    if fwdBias < 0
        % going down the feet land ~5 cm past the target, toward the nosing
        % below: keep a wider margin there (a foot 2 cm from it slid off)
        mNos = P.m_nosing_dn;
    end
end
for i = 1:4
    % look ahead at most one swing: for a stance leg the next touchdown is a
    % whole cycle away, and a velocity spike times that put targets metres off
    dtd = min(max(s.t_td(i) - t, 0), (1 - G.duty) * G.period);
    % predicted hip position at touchdown from the MEASURED body: footholds tied
    % to the reference let the body drift away from its feet (in-place trot
    % drifted 24 cm sideways and rolled 27 deg). Position error is corrected by
    % the body controller and through the Raibert velocity term.
    pb = est.p_WB(1:2) + est.v_WB(1:2) * dtd;
    if s.gait == 2 && P.fh_crawl_ref
        % crawl: hips from the reference without its sway shift; from the
        % measured body a lateral lag put each foot further under the body
        % and the sway grew until W rolled over (flat, 4 s)
        pb = s.p_ref(1:2) + s.v_ref(1:2) * dtd;
    end
    if stairs.detected && P.fh_stairs_ref
        % along the flight, from the reference (the crawl sway moved the
        % measured body +-10 cm and the target jumped between treads)
        dS = stairs.direction(1:2); dS = dS / max(norm(dS), 1e-6);
        pbRef = s.p_ref(1:2) + s.v_ref(1:2) * dtd;
        pb = pb + dS * (dS' * (pbRef - pb));
    end
    yawTd = s.yaw + s.yaw_rate * dtd;
    Rtd = [cos(yawTd) -sin(yawTd); sin(yawTd) cos(yawTd)];
    tst = G.duty * G.period;
    pn = P.p_nom(1:2, i); pn(1) = pn(1) * cos(s.pitch);
    vErr = est.v_WB(1:2) - s.v_ref(1:2);
    if norm(vErr) > P.v_err_max                % a lurch (step down) must not drag the feet after it
        vErr = vErr * (P.v_err_max / norm(vErr));
    end
    kR = P.k_raibert;
    if catchPush && ~stairs.detected, kR = P.k_raib_trot; end     % before a descent the body then fell behind and stuck (S17, EKF seed 0)
    step = kR * vErr;
    if s.gait == 1 && fwdBias > 0 && P.k_lat > 0
        % trot up, sideways: the feet landed only 0.11 s times the side speed
        % off their hips (the limit above). Stopping the body takes about 0.24 s,
        % so it swayed further each step, to 18 cm and 18 deg of roll (S17 up, seeds 4, 6, 7).
        % The side speed at touchdown is predicted from how far the body is off the line
        % between its two standing feet: it often turns round during the swing, and with
        % the speed of the moment seeds 2 and 3 swayed more
        uS = stairs.direction(:) / max(norm(stairs.direction), 1e-6); nL = [-uS(2); uS(1)];
        vL = nL' * (est.v_WB(1:2) - s.v_ref(1:2));
        j1 = 1; j2 = 4;                                % the other diagonal: FR + RL or FL + RR
        if i == 1 || i == 4, j1 = 2; j2 = 3; end
        way = 0;
        if t >= s.t_lo(i) && t < s.t_td(i) && est.contact(j1) && est.contact(j2)
            f1 = est.p_feet(1:2, j1); df = est.p_feet(1:2, j2) - f1; al = df' * uS;
            if abs(al) > 0.2
                on = f1 + df * ((est.p_WB(1:2) - f1)' * uS) / al;     % the line beside the body
                off = min(max(nL' * (est.p_WB(1:2) - on), -0.1), 0.1);
                vL = vL + P.a_lat * dtd * off;
                way = 0.5 * P.a_lat * dtd^2 * off;
            end
        end
        step = step + nL * (P.k_lat * min(max(vL, -P.v_lat_max), P.v_lat_max) + way - nL' * step);
    end
    if wPush > 0
        % a push of 400 N for 0.2 s from the side gave the body 0.9 m/s; the feet moved 3 cm
        % for it (the limit above), landed in their usual places and the robot tipped over
        vP = est.v_WB(1:2) - s.v_ref(1:2); way = zeros(2, 1);
        j1 = 1; j2 = 4;                                % the standing diagonal: FR + RL or FL + RR
        if i == 1 || i == 4, j1 = 2; j2 = 3; end
        if inSwingNow(t, s, i) && est.contact(j1) && est.contact(j2)
            f1 = est.p_feet(1:2, j1); df = est.p_feet(1:2, j2) - f1; nf = [-df(2); df(1)] / max(norm(df), 0.1);
            off = min(max(nf' * (est.p_WB(1:2) - f1), -0.15), 0.15);     % body off the line between them: it falls away from it
            vP = vP + P.a_lat * dtd * off * nf;
            way = 0.5 * P.a_lat * dtd^2 * off * nf;
        end
        nP = norm(vP); vP = vP * min(1, P.v_push_max / max(nP, 1e-6));
        cap = Rtd' * (P.k_push * vP + way);            % along and across the body, within the legs' reach
        side = sign(P.p_nom(2, i));
        cap(1) = min(max(cap(1), -P.reach_push(1)), P.reach_push(1));
        cap(2) = side * min(max(side * cap(2), P.reach_push(3) - abs(P.p_nom(2, i))), P.reach_push(2));
        step = (1 - wPush) * step + wPush * (Rtd * cap);
    end
    onDn = stairs.detected && fwdBias < 0 && P.s2s_dn > 0;      % trot backwards down the stairs: the same law with its own fit
    if s.gait == 1 && (P.s2s > 0 && ~stairs.detected || onDn) && inSwingNow(t, s, i)
        % flat trot, sideways: footholds from a step-to-step model fitted to simulated runs.
        % The speed alone says too little: a roll and a roll rate left over from the last step
        % become side speed in the next one. With the laws above the feet answered them with
        % the wrong sign, and after a 200 N push the body swayed on at 0.25 m/s until the cup spilled
        j1 = 2; j2 = 3; sg = 1;                        % FR + RL land, FL + RR stand
        if i == 2 || i == 3, j1 = 1; j2 = 4; sg = -1; end
        cy = cos(s.yaw); sy = sin(s.yaw);
        f1 = est.p_feet(1:2, j1); df = est.p_feet(1:2, j2) - f1; al = [cy sy] * df;
        if abs(al) > 0.2
            db = est.p_WB(1:2) - f1;
            off = [-sy cy] * (db - df * ([cy sy] * db) / al);     % body beside the line between the standing feet
            vL = [-sy cy] * (est.v_WB(1:2) - s.v_ref(1:2));
            tau = min(max(dtd, P.s2s_tau(1)), P.s2s_tau(end));
            g = zeros(4, 1); x0 = zeros(4, 1);
            for k = 1:4
                g(k) = interp1(P.s2s_tau, P.s2s_G(k, :), tau);
                x0(k) = sg * interp1(P.s2s_tau, P.s2s_nom(k, :), tau);      % the same in undisturbed walking
            end
            dx = [off; vL; rollNow - s.roll_lp; est.w_B(1)] - x0;
            side = sign(P.p_nom(2, i));
            sh = g' * dx;
            if onDn
                % down the stairs the treads fix where the feet land along the flight. A foot further out then
                % also turns the line between the standing feet, and the body falls to its side of it: along
                % the stairs too. With the law above it stopped 30 cm behind its path and fell. So this fit
                % has the lag and the speed along the stairs in it, with the sign of the diagonal
                tau = min(max(dtd, P.s2s_tau_dn(1)), P.s2s_tau_dn(end));
                zD = [sg * [off; vL; rollNow - s.roll_lp; est.w_B(1)]; [cy sy] * (est.p_WB(1:2) - s.p_ref(1:2)); ...
                    [cy sy] * (est.v_WB(1:2) - s.v_ref(1:2))];
                sh = 0;
                for k = 1:6
                    sh = sh + sg * interp1(P.s2s_tau_dn, P.s2s_G_dn(k, :), tau) * (zD(k) - interp1(P.s2s_tau_dn, P.s2s_nom_dn(k, :), tau));
                end
            end
            out = side * (sh - vL * dtd);              % the body's way until touchdown is in g and in pb
            out = side * min(max(out, P.reach_push(3) - abs(P.p_nom(2, i))), P.reach_push(2));
            if onDn, out = min(max(out, -P.s2s_cap_dn), P.s2s_cap_dn); end
            nL = Rtd(:, 2);
            % fitted on side speeds up to 0.6 m/s; a push of 800 N gives 2 m/s: there the law above
            wS = P.s2s * min(max((P.s2s_v(2) - abs(vL)) / (P.s2s_v(2) - P.s2s_v(1)), 0), 1);
            if onDn, wS = P.s2s_dn; end                % no better law to hand over to on the stairs
            step = step + wS * nL * (out - nL' * step);
        end
    end
    pxy = pb + Rtd * pn + s.v_ref(1:2) * tst / 2 + step;
    if catchPush && inSwingNow(t, s, i)
        % the rest of a long catching step is left to the next one: feet that moved 0.42 to
        % 0.55 m past the body in 0.25 s took the knees to 15 to 19 rad/s (limit 14)
        go = pxy - pb - s.lo_rel(:, i); ng = norm(go);
        if ng > P.push_travel
            pxy = pb + s.lo_rel(:, i) + go * (P.push_travel / ng);
        end
    end
    if s.side.step, pxy = pSide + Rtd * P.p_nom(1:2, i); end      % the quick side step: straight to its place
    fromFloor = false;
    [zg, pxy] = stairTerrain(pxy, stairs, mNos, P.m_riser, fwdBias, s.z0);
    inSwing = t >= s.t_lo(i) && t < s.t_td(i);
    if ~inSwing
        s.lo_xy(:, i) = est.p_feet(1:2, i);   % where the foot stands before its swing
        s.lo_rel(:, i) = est.p_feet(1:2, i) - est.p_WB(1:2);
        s.lo_z(i) = est.p_feet(3, i);
    end
    if stairs.detected && s.gait >= 1 && fwdBias ~= 0 && P.fh_one_tread
        % crawl on the flight: every swing from a tread goes exactly one tread
        % up (down), to its middle. A front foot that fell just short of a
        % riser stayed on its tread and then had to jump two (15 rad/s calf);
        % feet land ~6 cm past the target, so a target clamped at a margin
        % left 3 cm to the riser.
        % zone from the position, with the current model (zone numbers shift
        % when the perceived flight grows, seen from the top landing)
        jc = stairZone(s.lo_xy(:, i), stairs); jr = stairZone(pxy, stairs);
        nS = double(stairs.n_steps);
        jt = jr;
        if fwdBias > 0 && s.gait == 1 && jc == 0 && nS >= 1
            % trot onto the stairs: the first tread only if that swing is at most
            % P.trot_up_max long, else one more step on the floor (P.first_min
            % from the riser). A foot 0.30 m before the first riser went to tread 1
            % in one 0.42 m swing: it flew at 6 m/s, landed 13 cm past its target,
            % stayed a tread ahead of its hip and the robot pitched back
            % (S17 up, seeds 4, 6, 9). On the flight the trot keeps the crawl rule
            % (one tread up each swing): the nearest tread made it stall.
            a1 = zoneMid(pxy, 1, stairs, mNos, P.m_riser);
            jt = min(jr, 1);
            upMax = P.trot_up_max;
            if i == 3 && P.up_lead > 0 && s.t_up > 0 && abs(s.t_td(i) - s.t_up) < 0.25 * G.period
                upMax = upMax + P.up_more;      % its turn: a few mm over the limit cost it a whole cycle
            end
            if (a1 - s.lo_xy(:, i))' * stairs.direction(:) > upMax
                jt = 0;
            end
            if (Rtd * pn)' * stairs.direction(:) < 0 && P.up_ahead > 0 && ...
                    (a1 - P.aim_short * stairs.direction(:) - (pb + Rtd * pn))' * stairs.direction(:) > P.up_ahead
                % a rear foot not before its hip is close enough: one cycle early it landed
                % 30 cm ahead of the hip, the robot leaned back and fell (S17 up, seed 6)
                jt = 0;
            end
        elseif fwdBias > 0
            if jr > jc + 1 || (jr <= jc && jc >= 1 && jc < nS)
                jt = jc + 1;
            end
            if s.gait == 1 && P.up_trail > 0 && (Rtd * pn)' * stairs.direction(:) < 0
                % trot up: a rear foot waits on its tread when the body lags. Landed under
                % the body it cannot push it uphill any more: the body stopped, tipped back
                % and fell (S17 up, 100 N push to the right). Decided before liftoff.
                up = jt > jc && jc >= 1;
                if ~inSwing || (up && ~s.dn_down(i))
                    s.dn_stay(i) = false;
                    if up
                        aT = zoneMid(pxy, jt, stairs, mNos, P.m_riser);
                        pBody = est.p_WB(1:2) + s.v_ref(1:2) * dtd;
                        s.dn_stay(i) = (pBody - aT)' * stairs.direction(:) < P.up_trail;
                    end
                end
                s.dn_down(i) = up;
                if s.dn_stay(i), jt = min(jt, jc); end
            end
        else
            if nS >= 1 && jc == nS && (Rtd * pn)' * stairs.direction(:) > 0
                % leaving the top landing: a trailing foot goes down once both
                % leading feet stand P.leave_gap steps below it, not before.
                % By distance to the edge, a few cm decided: with both rear
                % feet still up there, the front foot went to the third step
                % down, 52 deg tilt, hip and knee at their limits (S17 down,
                % seeds 16, 18 and 19)
                jLead = 0;
                for j = 1:4
                    if (Rtd * P.p_nom(1:2, j))' * stairs.direction(:) < 0
                        jLead = max(jLead, stairZone(s.lo_xy(:, j), stairs));
                    end
                end
                jt = jc;
                if jc - jLead >= min(P.leave_gap, nS)
                    jt = jc - 1;
                    if s.gait == 1
                        % trot: only once its own next foothold comes within
                        % P.trot_leave_d of the edge. Stepping down with the hip still
                        % 0.3 m back on the landing put both stance feet below the body:
                        % it tipped back uphill and stalled (S17 down, seeds 2, 3)
                        uS = stairs.direction(:);
                        dE = pxy' * uS - 0.5 * (stairs.nosing(1:2, 1, nS) + stairs.nosing(1:2, 2, nS))' * uS;
                        if dE > P.trot_leave_d
                            jt = jc;
                        end
                    end
                end
            elseif jr < jc - 1 || (jr >= jc && jc >= 1 && jc < nS)
                jt = jc - 1;
            elseif jc == 0 && jr > 0
                % a foot already on the floor does not go back up: its next
                % foothold fell on the first tread, the body rose 4 cm for it
                % and stretched the leg to its stop (S17 down, seeds 16, 18, 19)
                jt = 0;
            end
            if s.gait == 1 && P.dn_trail > 0 && (Rtd * pn)' * stairs.direction(:) > 0
                % trot down: a trailing foot waits on its tread when the body lags. The footholds
                % follow the plan, so with the body behind it the front feet came down almost under
                % it, took nearly all the load (rear feet 10 to 30 N), the push downhill was gone
                % and the body stopped (S17 down on the EKF, seeds 0, 13, 15, 16). Decided before liftoff,
                % or in the swing when only then the edge comes within P.trot_leave_d
                down = jt < jc && jt >= 1;
                vSide = abs([-stairs.direction(2), stairs.direction(1)] * est.v_WB(1:2));
                % pushed sideways just after liftoff: the foot may still go back to its tread
                late = down && inSwing && ~s.dn_stay(i) && P.dn_trail_v > 0 && vSide > P.v_push(1) && t - s.t_lo(i) < P.dn_change_t;
                if ~inSwing || (down && ~s.dn_down(i)) || late
                    s.dn_stay(i) = false;
                    if down
                        aT = zoneMid(pxy, jt, stairs, mNos, P.m_riser);
                        pBody = est.p_WB(1:2) + s.v_ref(1:2) * dtd;
                        s.dn_stay(i) = (aT - pBody)' * stairs.direction(:) < P.dn_trail + P.dn_trail_v * max(vSide - 0.1, 0);
                        if late && s.dn_stay(i), s.td_held(i) = false; end
                    end
                end
                s.dn_down(i) = down;
                if s.dn_stay(i), jt = max(jt, jc); end
            end
            if s.gait == 1 && (Rtd * pn)' * stairs.direction(:) < 0
                % trot down: a leading foot goes at most P.trot_dn_spread treads below
                % the highest trailing foot (its target while it swings). The rear feet
                % ran two treads ahead of the front feet still on the top landing; the
                % legs reached their stops, the body stalled, pitched up 28 deg and a
                % rear foot came down on a riser face (S17 down, seeds 2, 3)
                jTr = 0;
                for j = 1:4
                    if (Rtd * P.p_nom(1:2, j))' * stairs.direction(:) > 0
                        jj = stairZone(s.lo_xy(:, j), stairs);
                        if s.td_held(j)
                            jj = stairZone(s.p_td(1:2, j), stairs);
                        end
                        jTr = max(jTr, jj);
                    end
                end
                jt = max(jt, min(jc, jTr - P.trot_dn_spread));
                if jt < jc && jc == nS && P.dn_leave > 0
                    % the leading feet leave the top landing in a fixed order: the right one
                    % first, once the tread below lies at most P.dn_leave ahead of its hip, and
                    % the left one half a cycle later. A few cm decided the order: with the left
                    % one first (tread 16 to 25 cm ahead) it stayed a tread ahead of its hip
                    % all the way down, the body trailed its plan by up to 11 cm and a calf hit
                    % its straight stop (S17 down, seeds 2, 3, 7, 23). A distance limit alone also
                    % held the right foot back at 21 cm, and the robot tipped over (seed 19)
                    aT = zoneMid(pxy, jt, stairs, mNos, P.m_riser) + P.aim_dn_back * stairs.direction(:);
                    mateUp = mod(i, 2) == 0 && stairZone(s.lo_xy(:, max(i - 1, 1)), stairs) == nS;
                    if mateUp || -(aT - (pb + Rtd * pn))' * stairs.direction(:) > P.dn_leave
                        jt = jc;
                    end
                end
                if jt < jc && P.dn_reach > 0
                    % a leading foot stays on its tread while the next one lies more than
                    % P.dn_reach behind its hip at touchdown. One rear foot ran a whole tread
                    % ahead (target 0.35 m behind its hip), the one-tread-per-step rule kept
                    % it there and its calf hit the straight stop at every touchdown
                    % (S17 down, seeds 2, 3, 7)
                    aT = zoneMid(pxy, jt, stairs, mNos, P.m_riser) + P.aim_dn_back * stairs.direction(:);
                    pHip = pb + Rtd * pn;
                    if -(aT - pHip)' * stairs.direction(:) > P.dn_reach
                        jt = jc;
                    end
                end
            end
        end
        if jt ~= jr || (jt >= 1 && jt < nS)
            aim = zoneMid(pxy, jt, stairs, mNos, P.m_riser);
            if fwdBias > 0
                % going up, the feet land 4 to 9 cm past the target: only 3 cm
                % from the next riser the shin, bowed forward, touched it while
                % the leg straightened (metrics.shinContact, S17 up, seed 7)
                aim = aim - P.aim_short * stairs.direction(:);
            elseif s.gait == 1 && (Rtd * pn)' * stairs.direction(:) < 0
                % trot down, leading feet: aimed P.aim_dn_back up the tread, closer to
                % the body. They land past the aim and the rear calf reached its
                % straight stop at every touchdown (S17 down, seeds 2, 3, 7)
                aim = aim + P.aim_dn_back * stairs.direction(:);
            end
            [zg, pxy] = stairTerrain(aim, stairs, mNos, P.m_riser, 0, s.z0);
        end
        fromFloor = fwdBias > 0 && jc == 0 && jt >= 1;
        if fwdBias > 0 && s.gait == 1 && nS >= 1 && jt == nS
            % trot up: feet keep P.m_land_up from the last edge. Aimed 7 cm past it, the rear
            % left foot touched down 3 to 5 cm from it, 50 ms early (S17 up, EKF)
            uS = stairs.direction(:);
            dE = pxy' * uS - 0.5 * (stairs.nosing(1:2, 1, nS) + stairs.nosing(1:2, 2, nS))' * uS;
            if dE < P.m_land_up
                [zg, pxy] = stairTerrain(pxy + (P.m_land_up - dE) * uS, stairs, mNos, P.m_riser, 0, s.z0);
            end
        end
        if fwdBias < 0 && s.gait == 1 && jc >= 1 && jt == 0 && P.dn_floor > 0
            % trot down: the step from the last tread onto the floor is at most P.dn_floor
            % long. A foot that had waited on the top landing caught up here in one swing
            % of up to 45 cm and its knee reached 17.6 rad/s (S17 down, seeds 8, 12);
            % the steps on the floor after it make up the rest
            uS = stairs.direction(:);
            stride = (s.lo_xy(:, i) - pxy)' * uS;
            if stride > P.dn_floor
                [zg, pxy] = stairTerrain(pxy + (stride - P.dn_floor) * uS, stairs, mNos, P.m_riser, 0, s.z0);
            end
        end
        if fwdBias < 0 && s.gait == 1 && nS >= 1 && jt == nS
            % trot down: a foot that stays on the top landing keeps P.m_land from its
            % edge. The leading foot's last step up there landed 1 to 2 cm from it
            % (S17 down, nominal and seeds 1, 5)
            uS = stairs.direction(:);
            dE = pxy' * uS - 0.5 * (stairs.nosing(1:2, 1, nS) + stairs.nosing(1:2, 2, nS))' * uS;
            if dE < P.m_land
                [zg, pxy] = stairTerrain(pxy + (P.m_land - dE) * uS, stairs, mNos, P.m_riser, 0, s.z0);
            end
        end
    end
    if stairs.detected && s.gait >= 1 && fwdBias > 0 && P.first_gap > 0 && stairZone(pxy, stairs) == 0
        % last step on the bottom landing: close to the first riser, so the
        % step onto the stairs is not twice as long as the others (0.51 m in
        % 0.32 s took the thigh to 88 % of its speed limit)
        uS = stairs.direction(:);
        gap = 0.5 * (stairs.nosing(1:2, 1, 1) + stairs.nosing(1:2, 2, 1))' * uS - pxy' * uS;
        stride = (s.v_ref(1:2)' * uS) * G.period;
        if gap > P.first_gap && gap < stride + 2 * P.fh_bias       % the next step takes the stairs
            % the rest shared between this step and the next one, which
            % ends in the middle of the first tread
            g1 = max(P.first_gap, (stride + gap - 0.5 * stairs.tread_d(1)) / 2);
            pxy = pxy + max(gap - g1, 0) * uS;
        elseif gap < P.first_min
            % not closer: the foot lands past its target, and the ball foot rolls
            % 2 cm forward while the shin comes upright over it. From 0.11 m it
            % ended at the first riser and the shin touched (metrics.shinContact)
            pxy = pxy - (P.first_min - gap) * uS;
        end
    end
    if stairs.detected && inSwing && s.td_held(i) && (P.fh_hold_swing || ...
            (s.gait >= 1 && P.fh_hold_tread && abs(zg + P.r_foot - s.p_td(3, i)) > P.step_dz))
        % the tread chosen at liftoff stays: near a nosing the choice flipped
        % in mid-swing, the leg reversed at 97 % of its torque limit and the
        % foot landed one tread behind (S17 down, seed 9)
        pxy = s.p_td(1:2, i); zg = s.p_td(3, i) - P.r_foot;
    end
    if stairs.detected && abs(zg + P.r_foot - s.lo_z(i)) > min(s.guard.dz_max, P.guard.riser_max)
        % more than one step up or down: the foot goes back to where it stood
        pxy = s.lo_xy(:, i); zg = s.lo_z(i) - P.r_foot;
    end
    if stairs.detected && stairs.n_steps >= 1 && stairZone(pxy, stairs) >= 1
        % not past the side of the stairs: pushed with 200 N, the robot stepped 80 cm off
        % the middle of a flight that ends at 60 cm, and fell
        jS = min(stairZone(pxy, stairs), double(stairs.n_steps));
        uS = stairs.direction(:); nL = [-uS(2); uS(1)];
        b1 = nL' * stairs.nosing(1:2, 1, jS); b2 = nL' * stairs.nosing(1:2, 2, jS);
        if abs(b2 - b1) > 0.6                          % wide enough to stand on: a real edge pair
            at = nL' * pxy;
            pxy = pxy + (min(max(at, min(b1, b2) + P.m_side), max(b1, b2) - P.m_side) - at) * nL;
        end
    end
    s.td_held(i) = inSwing;
    s.p_td(:, i) = [pxy; zg + P.r_foot];
    fh.p_touchdown(:, i) = [pxy; zg + P.r_foot];
    s.z_td(i) = zg;
    fh.p_liftoff(:, i) = est.p_feet(:, i);
    fh.n_touchdown(:, i) = [0; 0; 1];
    fh.t_liftoff(i) = s.t_lo(i);
    fh.t_touchdown(i) = s.t_td(i);
    fh.apex_h(i) = G.apex;
    if s.gait == 1 && fromFloor
        % trot onto the stairs: the longest steps of the climb. The foot skimmed the first
        % tread at 3 to 4 m/s, 80 ms before landing, 1 to 4 cm past its edge (S17 up, EKF)
        fh.apex_h(i) = P.apex_first;
    end
    fh.swing_via(:, i) = fh.p_touchdown(:, i);
end

% --- gait schedule bus ---------------------------------------------------------------
gait = P.tpl.gait;
gait.gait = mission.gait;
if ~walking
    gait.gait = GaitType.STAND;
end
gait.phase = phase;
gait.period = G.period;
for i = 1:4
    sw = t >= s.t_lo(i) && t < s.t_td(i);
    gait.stance(i) = ~sw;
    gait.t_to_liftoff(i) = 0;
    gait.t_to_touchdown(i) = 0;
    if sw
        gait.t_to_touchdown(i) = s.t_td(i) - t;
    elseif s.t_lo(i) < P.never
        gait.t_to_liftoff(i) = s.t_lo(i) - t;
    end
    for k = 1:P.n_mpc
        tk = t + (k - 1) * P.dt_mpc;
        gait.contact_horizon(i, k) = ~(walking && legSwingAt(tk, i, s, G));
    end
end

% --- body reference bus ------------------------------------------------------------------
body = P.tpl.body;
body.p_now = pNow;
yb = s.yaw + yawScan;
body.q_now = [cos(yb / 2); 0; 0; sin(yb / 2)];
qp = [cos(-s.pitch / 2); 0; sin(-s.pitch / 2); 0];       % nose up = negative rotation about body y
body.q_now = quatMul(body.q_now, qp);
body.v_now = s.v_ref;
if held, body.v_now(1:2) = 0; end           % the path stands still
body.v_now(1:2) = body.v_now(1:2) + s.shift_v;
body.w_now = [0; 0; s.yaw_rate + rateScan];
% crawl: the horizon carries the body shift ahead of each coming swing
% (controller W's MPC), the same rule as s.shift stepped at DT_MPC
sh = s.shift; shv = s.shift_v;
ps = s.p_ref; vs = s.v_ref;                 % the side step ahead
for k = 1:P.n_mpc
    tk = (k - 1) * P.dt_mpc;
    pk = s.p_ref + s.v_ref * tk; vk = s.v_ref;
    if returning && P.quick.on
        if k > 1
            for j = 1:3
                vs(1:2) = stepMove(vs(1:2), pSide - ps(1:2), P.ret, P.dt_mpc / 3, 1 + (s.side.goal == 0)); ps = ps + vs * P.dt_mpc / 3;
            end
        end
        pk = ps; vk = vs;
    end
    if s.gait == 2 && k > 1 && P.shift_horizon
        jk = 0;
        for la = 0:0.04:0.6
            for i = 1:4
                if jk == 0 && legSwingAt(t + tk + la, i, s, G)
                    jk = i;
                end
            end
        end
        if jk > 0
            ck = shiftCentre(est, jk, G.rear_min);
            gs = G.shift;
            if P.p_nom(1, jk) < 0, gs = G.shift_rear; end
            gk = gs * (ck - s.p_ref(1:2) - comOff);
            if P.shift_w > 0
                [sh, shv] = shiftMove(sh, shv, gk, G.shift_w, P.dt_mpc);
            else
                dk = (gk - sh) * min(P.dt_mpc / G.tau_shift, 1);
                if norm(dk) > P.shift_rate * P.dt_mpc
                    dk = dk * (P.shift_rate * P.dt_mpc / norm(dk));
                end
                sh = sh + dk;
            end
        end
    end
    pk(1:2) = pk(1:2) + sh;
    body.x_ref(:, k) = [0; -s.pitch; yb + (s.yaw_rate + rateScan) * tk; pk; 0; 0; s.yaw_rate; vk + [shv; 0]];
end

ee = P.tpl.ee;
ee.task = EeTask.POSTURE;
ee.q = [1; 0; 0; 0];
if mission.ee_task == EeTask.GRASP && mission.mode == MissionMode.PLACE
    ep = est;
    if ~s.place.init && s.cup.init, ep.p_tcp = s.cup.p; end            % from the carry path's reference: no step
    [ee, s.place] = placePlan(s.place, t, ep, s.spot, P.place, ee);
    s.grasp.init = false;
elseif mission.ee_task == EeTask.GRASP && mission.mode == MissionMode.PICK_PADDLE && nargin > 7
    ob = objects;                                  % known place, height from the feet (no drift)
    ob.p(:, 1) = [P.pad_stand(1:2); P.pad_stand(3) + mean(est.p_feet(3, :))];
    ob.seen(1) = true;
    [ee, s.grasp] = graspPlan(s.grasp, t, est, ob, P.graspPad, ee);
    s.place.init = false;
elseif mission.ee_task == EeTask.GRASP && nargin > 7
    [ee, s.grasp] = graspPlan(s.grasp, t, est, objects, P.grasp, ee);
    if s.grasp.phase == 3, s.spot = [s.grasp.grip(1:2); s.grasp.grip(3) - mean(est.p_feet(3, :))]; end
    s.place.init = false;
else
    s.grasp.init = false; s.place.init = false;
end
if mission.ee_task == EeTask.CARRY_CUP
    [ee, s.cup] = cupPlan(s.cup, t, est, s.p_ref, s.v_ref, s.yaw, s.yaw_rate, s.pitch, P.cup, ee);
else
    s.cup.init = false;
end
if nargin > 6 && mission.mode == MissionMode.TABLE_TENNIS && mission.strike_enable
    if mission.target_zone < 0           % fun task L1: keep the ball bouncing on the paddle (legs stand)
        ee = keepUpPlan(t, ball, est, P.keepup, P.ball);
    else                                 % L2 to L4: return the launcher's balls, to the zone asked for
        Tg = P.table; Tg.z = tableHeight(P.table, est, P.r_foot);
        eh = est; Rf = playFrame(P.table); ny = Rf(1:2, 2);
        eh.p_WB(1:2) = eh.p_WB(1:2) + ny * s.lean + Rf(1:2, 1) * s.fore.goal - s.shift + (pSide - s.p_ref(1:2));   % where the shift and the steps bring the body until the hit
        [ee, s.ret] = returnPlan(s.ret, t, ball, eh, mission.target_zone, P.ret, P.ball, Tg, mission.aim_point);
    end
end
post = P.tpl.post;
post.q_nom = P.q_stand;
post.w_posture = ones(18, 1);
end

function b = walkMode(m)
% Mission modes in which the body walks toward mission.goal_pose.
b = m == MissionMode.WALK || m == MissionMode.APPROACH_PEDESTAL || m == MissionMode.CLIMB || m == MissionMode.DESCEND;
end

function d = travel(tr, v0, v, a)
% Way covered in tr from speed v0, changing to v at acceleration a.
ta = min(abs(v - v0) / a, tr);
d = v0 * ta + 0.5 * sign(v - v0) * a * ta^2 + v * (tr - ta);
end

function [p, v] = shiftMove(p, v, goal, w, dt)
% Critically damped motion to the goal, exact over dt: p and v stay consistent.
e = p - goal; c = v + w * e; d = exp(-w * dt);
p = goal + (e + c * dt) * d;
v = (v - w * c * dt) * d;
end

function b = onFlight(xy, st, reach)
% Base within reach (m) of the stair flight, along its direction.
u = st.direction(:);
n = double(st.n_steps);
a0 = 0.5 * (st.nosing(1:2, 1, 1) + st.nosing(1:2, 2, 1))' * u;
a1 = 0.5 * (st.nosing(1:2, 1, n) + st.nosing(1:2, 2, n))' * u;
a = xy(:)' * u;
b = a > a0 - reach && a < a1 + reach;
end

function j = stairZone(xy, st)
% Stair zone of xy: 0 bottom landing, k tread k (past nosing k), n top landing.
u = st.direction(:);
a = xy(:)' * u;
j = 0;
for k = 1:double(st.n_steps)
    if a >= 0.5 * (st.nosing(1:2, 1, k) + st.nosing(1:2, 2, k))' * u
        j = k;
    end
end
end

function xy = zoneMid(xy, j, st, mNos, mRis)
% xy moved along the flight to the middle of the safe part of zone j.
u = st.direction(:);
n = double(st.n_steps);
a = xy(:)' * u;
aN = zeros(n, 1);
for k = 1:n
    aN(k) = 0.5 * (st.nosing(1:2, 1, k) + st.nosing(1:2, 2, k))' * u;
end
if j < 1
    m = aN(1) - mRis;
elseif j >= n
    m = aN(n) + mNos + 0.1;
else
    m = 0.5 * (aN(j) + mNos + aN(j + 1) - mRis);
end
xy = xy(:) + (m - a) * u;
end

function q = quatMul(a, b)
q = [a(1) * b(1) - a(2:4)' * b(2:4); a(1) * b(2:4) + b(1) * a(2:4) + cross(a(2:4), b(2:4))];
end

function d = firstRear(est, mission, stairs)
% Start of the crawl backward down the stairs: how much further (m) from the edge the rear
% right foot stands than the rear left one (which normally goes first), 0 otherwise.
d = 0;
if stairs.detected
    dirS = stairs.direction(:);
    q = est.q_WB(:);
    hd = [1 - 2 * (q(3)^2 + q(4)^2); 2 * (q(1) * q(4) + q(2) * q(3))];
    if (mission.goal_pose(1:2) - est.p_WB(1:2))' * dirS < -0.2 && hd' * dirS > 0
        d = (est.p_feet(1:2, 3) - est.p_feet(1:2, 4))' * dirS;
    end
end
end

function c = shiftCentre(est, j, rearMin)
% Where the centre of mass goes for the swing of foot j: the middle of the other three feet.
% Swing of a front foot: at least rearMin (m) in front of the line of the rear feet, as far as
% half the weight on the standing front foot does it. The load comes from the rear foot on the
% side of the swing, so the distance to the diagonal line does not change.
w = ones(4, 1) / 3; w(j) = 0;
if j < 3 && rearMin > 0
    a = est.p_feet(1:2, 3); e = est.p_feet(1:2, 4) - a;
    D = abs([-e(2) e(1)] * (est.p_feet(1:2, 3 - j) - a)) / max(norm(e), 1e-6);
    wf = min(max(rearMin / max(D, 1e-3), 1 / 3), 0.5);
    w(3 - j) = wf;
    w(j + 2) = 2 / 3 - wf;
end
c = est.p_feet(1:2, :) * w;
end

function m = stepMargin(est, j, tc)
% Distance (m) of the point the body is heading for (CoM plus tc times its speed)
% inside the triangle of the feet other than j, negative outside.
c = est.com_W(1:2) + tc * est.v_WB(1:2);
f = zeros(2, 3); n = 0;
for i = 1:4
    if i ~= j && n < 3
        n = n + 1;
        f(:, n) = est.p_feet(1:2, i);
    end
end
m = 1e9; mid = sum(f, 2) / 3;
for k = 1:3
    a = f(:, k); e = f(:, mod(k, 3) + 1) - a;
    nrm = [-e(2); e(1)] / max(norm(e), 1e-6);
    if nrm' * (mid - a) < 0, nrm = -nrm; end
    m = min(m, nrm' * (c(:) - a));
end
end

function b = anySwing(s, t)
b = any(t >= s.t_lo & t < s.t_td);
end

function sw = legSwingAt(tk, i, s, G)
if tk < s.t0
    sw = tk >= s.t_lo(i) && tk < s.t_td(i);
    return
end
tau = (tk - s.t0) / G.period + G.off(i) + s.ph;
sw = (tau - floor(tau)) >= G.duty && ~(s.side.step && tk >= s.t0 + G.period);     % the side step is one cycle
end

function y = inSwingNow(t, s, i)
y = t >= s.t_lo(i) && t < s.t_td(i);
end
