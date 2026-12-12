function [gait, fh, body, ee, post, s] = planningStep(s, t, est, mission, P)
%PLANNINGSTEP One 50 Hz step of planning on flat ground: gait clock, Raibert
%   footholds, body reference toward mission.goal_pose, nominal posture.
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
    s.init = true;
end

% --- gait selection ----------------------------------------------------------
want = 0;
if mission.gait == GaitType.TROT
    want = 1;
elseif mission.gait == GaitType.CRAWL
    want = 2;
end
if want ~= s.gait
    if s.gait == 0 || want == 0 || ~anySwing(s, t)
        s.gait = want;
        s.t0 = t + P.t_start;
        if want == 2
            s.t0 = t + P.crawl.t_start;     % let the body shift over the first support triangle
        end
    end
end
if s.gait == 1
    G = P.trot;
else
    G = P.crawl;
end
walking = s.gait > 0;

% --- per-leg schedule ----------------------------------------------------------
phase = zeros(4, 1);
for i = 1:4
    inSwing = t >= s.t_lo(i) && t < s.t_td(i);
    if walking && t >= s.t0
        tau = (t - s.t0) / G.period + G.off(i);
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
        ph = G.off(i);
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
if walking && mission.mode == MissionMode.WALK
    vmax = G.vmax * min(max(mission.speed_scale, 0), 1);
end
e = mission.goal_pose(1:2) - s.p_ref(1:2);
vc = P.k_goal * e(:);
nv = norm(vc);
if nv > vmax
    vc = vc * (vmax / max(nv, 1e-9));
end
dv = vc - s.v_ref(1:2);
ndv = norm(dv);
if ndv > P.a_max * dt
    dv = dv * (P.a_max * dt / ndv);
end
s.v_ref(1:2) = s.v_ref(1:2) + dv;
s.p_ref(1:2) = s.p_ref(1:2) + s.v_ref(1:2) * dt;
zGoal = P.h_stand;                                      % flat ground at z = 0 (map in G3)
dz = min(max(zGoal - s.p_ref(3), -P.z_rate * dt), P.z_rate * dt);
s.p_ref(3) = s.p_ref(3) + dz;
s.v_ref(3) = dz / dt;
yawGoal = s.yaw;
if mission.mode == MissionMode.WALK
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
if s.gait == 2
    [~, j] = min(s.t_lo - t + 1e6 * (s.t_lo < t & s.t_td < t));
    for i = 1:4
        if t >= s.t_lo(i) && t < s.t_td(i)
            j = i;
        end
    end
    % centroid of the three feet that stay down, from where they really are
    % (Raibert footholds land ahead of p_nom), world frame
    c = zeros(2, 1);
    for i = 1:4
        if i ~= j
            c = c + est.p_feet(1:2, i) / 3;
        end
    end
    shiftGoal = G.shift * (c - s.p_ref(1:2));
end
s.shift = s.shift + (shiftGoal - s.shift) * min(dt / G.tau_shift, 1);
pNow = s.p_ref;
pNow(1:2) = pNow(1:2) + s.shift;           % world-frame offset

% --- footholds (Raibert) -----------------------------------------------------------
fh = P.tpl.fh;
for i = 1:4
    dtd = max(s.t_td(i) - t, 0);
    % predicted hip position at touchdown from the MEASURED body: footholds tied
    % to the reference let the body drift away from its feet (in-place trot
    % drifted 24 cm sideways and rolled 27 deg). Position error is corrected by
    % the body controller and through the Raibert velocity term.
    pb = est.p_WB(1:2) + est.v_WB(1:2) * dtd;
    yawTd = s.yaw + s.yaw_rate * dtd;
    Rtd = [cos(yawTd) -sin(yawTd); sin(yawTd) cos(yawTd)];
    tst = G.duty * G.period;
    pxy = pb + Rtd * P.p_nom(1:2, i) + s.v_ref(1:2) * tst / 2 ...
        + P.k_raibert * (est.v_WB(1:2) - s.v_ref(1:2));
    fh.p_touchdown(:, i) = [pxy; P.r_foot];
    fh.p_liftoff(:, i) = est.p_feet(:, i);
    fh.n_touchdown(:, i) = [0; 0; 1];
    fh.t_liftoff(i) = s.t_lo(i);
    fh.t_touchdown(i) = s.t_td(i);
    fh.apex_h(i) = G.apex;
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
body.v_now = s.v_ref;
body.w_now = [0; 0; s.yaw_rate + rateScan];
for k = 1:P.n_mpc
    tk = (k - 1) * P.dt_mpc;
    body.x_ref(:, k) = [0; 0; yb + (s.yaw_rate + rateScan) * tk; pNow + s.v_ref * tk; 0; 0; s.yaw_rate; s.v_ref];
end

ee = P.tpl.ee;
ee.task = EeTask.POSTURE;
ee.q = [1; 0; 0; 0];
post = P.tpl.post;
post.q_nom = P.q_stand;
post.w_posture = ones(18, 1);
end

function b = anySwing(s, t)
b = any(t >= s.t_lo & t < s.t_td);
end

function sw = legSwingAt(tk, i, s, G)
if tk < s.t0
    sw = tk >= s.t_lo(i) && tk < s.t_td(i);
    return
end
tau = (tk - s.t0) / G.period + G.off(i);
sw = (tau - floor(tau)) >= G.duty;
end