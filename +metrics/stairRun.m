function r = stairRun(run, env, opts)
%STAIRRUN Stair-flight metrics of one run (STR-04, 05, 07, 08, 09, 10), ground truth only.
%   r = metrics.stairRun(run, env): run from metrics.loadRun, env the true
%   stair geometry (envGeometry / plantRun(...).env). Stairs ascend along +x
%   (W), riser k front face at env.x0(k + 1).
%   STR-04  footholds: at each touchdown (vertical foot force rising through
%           opts.Fon), distance along x from the foot centre to the nosing
%           behind it and to the riser face ahead, on the tread it landed on
%           (landings count their one edge). r.minNosing, r.minRiser (m),
%           r.touchdowns (count on the flight: between the first riser face
%           and the last nosing, incl. 0.3 m of each landing).
%   STR-05  r.swingHits: swing-foot collisions (gt.swing_collision_count).
%   STR-07  r.torqueRatio = max |tau_applied| / effort limit,
%           r.speedRatio = max |qd| / velocity limit, r.limitHits = times a
%           joint moves into opts.LimitTol of a position limit (legs+arm). A
%           joint that starts there is not counted until it leaves and comes
%           back: the Z1 rest posture (joint2 = joint3 = 0) sits on its stops.
%   STR-08  r.maxRoll; r.maxPitchErr = max |pitch - slope| while the base is
%           over the flight, opts.Inset inside its first riser and last nosing
%           (pitch positive nose up), both in rad.
%   STR-09  r.timePerRiser: time for the base to travel from the first riser
%           face to the last nosing (going down: the reverse), divided by n - 1
%           (NaN if not done). STR-08 pitch is compared with -slope when the
%           base faces down the flight.
%   STR-10  r.armContact: any arm or gripper contact.
%   r.pass.must / r.pass.should: STR-04, 05, 07, 08, 10 (the G3 set) at the
%   Must / Should levels; STR-09 is reported, not part of pass.
arguments
    run (1,1) struct
    env (1,1) struct
    opts.Fon (1,1) double = 30            % N, touchdown force threshold
    opts.LimitTol (1,1) double = deg2rad(1)
    opts.Slope (1,1) double = NaN         % rad, default from the riser/tread geometry
    opts.Inset (1,1) double = 0.3         % m, STR-08 pitch only with the base this far inside the flight (all feet on it)
end
g = run.gt;
nS = env.n_steps;
xr = env.x0(2:nS + 1); xr = xr(:)';
top = env.top(2:nS + 1); top = top(:)';
slope = opts.Slope;
if isnan(slope)
    slope = atan(mean(diff([0 top])) / mean(diff(xr)));
end
t = g.t(:);
pF = g.state.p_feet;                  % N x 3 x 4
fz = squeeze(g.f_contact(:, 3, :));   % N x 4

% STR-04 -------------------------------------------------------------
dN = inf; dR = inf; nTd = 0;
for i = 1:4
    on = fz(:, i) > opts.Fon;
    k = find(on(2:end) & ~on(1:end - 1)) + 1;
    for j = k(:)'
        x = pF(j, 1, i);
        if x < xr(1) - 0.3 || x > xr(end) + 0.3, continue, end
        nTd = nTd + 1;
        behind = xr(xr <= x); ahead = xr(xr > x);
        if ~isempty(behind), dN = min(dN, x - behind(end)); end
        if ~isempty(ahead), dR = min(dR, ahead(1) - x); end
    end
end
r.minNosing = dN; r.minRiser = dR; r.touchdowns = nTd;

% STR-05, 10 ------------------------------------------------------------
r.swingHits = double(g.swing_collision_count(end));
r.armContact = any(g.arm_contact(:));

% STR-07 ---------------------------------------------------------------
[tauMax, wMax, qLo, qHi] = jointLimits();
tau = g.tau_applied; qd = g.state.qd; q = g.state.q;
r.torqueRatio = max(max(abs(tau(:, 1:18)), [], 1) ./ tauMax(:)');
r.speedRatio = max(max(abs(qd(:, 1:18)), [], 1) ./ wMax(:)');
near = q(:, 1:18) < qLo(:)' + opts.LimitTol | q(:, 1:18) > qHi(:)' - opts.LimitTol;
r.limitHits = nnz(near(2:end, :) & ~near(1:end - 1, :));

% STR-08 ---------------------------------------------------------------
qw = g.state.q_WB;
roll = atan2(2 * (qw(:, 1) .* qw(:, 2) + qw(:, 3) .* qw(:, 4)), 1 - 2 * (qw(:, 2) .^ 2 + qw(:, 3) .^ 2));
pitch = -asin(max(min(2 * (qw(:, 1) .* qw(:, 3) - qw(:, 4) .* qw(:, 2)), 1), -1));   % nose up positive
xb = g.state.p_WB(:, 1);
onFlight = xb >= xr(1) + opts.Inset & xb <= xr(end) - opts.Inset;
r.maxRoll = max(abs(roll));
r.maxPitchErr = 0;
% facing down the flight (base x along -x) the expected pitch is nose down
yawB = atan2(2 * (qw(:, 1) .* qw(:, 4) + qw(:, 2) .* qw(:, 3)), 1 - 2 * (qw(:, 3) .^ 2 + qw(:, 4) .^ 2));
slopeB = slope * sign(cos(yawB));
if any(onFlight), r.maxPitchErr = max(abs(pitch(onFlight) - slopeB(onFlight))); end

% STR-09 ---------------------------------------------------------------
i0 = find(xb >= xr(1), 1); i1 = find(xb >= xr(end), 1);
if ~isempty(i0) && xb(1) > xr(end)          % going down: last nosing first
    i0 = find(xb <= xr(end), 1); i1 = find(xb <= xr(1), 1);
end
r.timePerRiser = NaN;
if ~isempty(i0) && ~isempty(i1) && nS > 1
    r.timePerRiser = (t(i1) - t(i0)) / (nS - 1);
end

lv = @(a, b) r.minNosing >= a(1) && r.minRiser >= a(2) && r.swingHits <= a(3) && ...
    r.torqueRatio <= b(1) && r.speedRatio <= b(2) && r.limitHits == 0 && ...
    r.maxRoll <= deg2rad(b(3)) && r.maxPitchErr <= deg2rad(b(4)) && ~r.armContact && nTd > 0;
r.pass.must = lv([0.04 0.02 2], [0.95 1.00 10 15]);
r.pass.should = lv([0.06 0.03 0], [0.80 0.80 5 8]);
end

function [tauMax, wMax, qLo, qHi] = jointLimits()
% Effort and speed limits (plantParams), position limits from the URDF.
persistent L
if isempty(L)
    P = plantParams();
    L.tau = P.motor.tau_max(1:18);
    L.w = P.motor.w_max(1:18);
    rbt = b2z1Tree('floating');
    names = b2z1JointMap();
    L.lo = zeros(18, 1); L.hi = zeros(18, 1);
    for k = 1:18
        for b = 1:rbt.NumBodies
            jt = rbt.Bodies{b}.Joint;
            if strcmp(jt.Name, names{k})
                L.lo(k) = jt.PositionLimits(1); L.hi(k) = jt.PositionLimits(2);
            end
        end
    end
end
tauMax = L.tau; wMax = L.w; qLo = L.lo; qHi = L.hi;
end
