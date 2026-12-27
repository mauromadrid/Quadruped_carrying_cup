function r = scanStill(run)
%SCANSTILL SCN-03 scan time and SCN-06 slip and drift during the scan.
%   r = metrics.scanStill(run). The scan is the first stretch of
%   run.mission.mode == SCAN (the only non ground-truth signal read: it is
%   the mission command, used to find the interval). Over it, from run.gt:
%   r.tScan   s, scan start to the mission leaving SCAN (map ready), NaN if
%             the scan never ended (SCN-03: <= 10 s Must, <= 5 s Should).
%   r.slip    m, largest horizontal foot displacement since scan start.
%   r.drift   m, largest horizontal base displacement since scan start.
%   r.fall    first-fall flag during the scan (metrics.runOutcome rule).
%   r.pass.scn03 / scn06, r.should.scn03 / scn06 (< 2 cm / < 1 cm).
arguments
    run (1,1) struct
end
mode = run.mission.mode(:);
tm = run.mission.t(:);
isScan = mode == MissionMode.SCAN;
k0 = find(isScan, 1);
r = struct('tScan', NaN, 'slip', NaN, 'drift', NaN, 'fall', false, 't0', NaN, 't1', NaN);
if isempty(k0)
    r.pass = struct('scn03', false, 'scn06', false);
    r.should = r.pass;
    return
end
k1 = find(~isScan(k0:end), 1) + k0 - 1;
t0 = tm(k0);
if isempty(k1)
    t1 = tm(end);
else
    t1 = tm(k1);
    r.tScan = t1 - t0;
end
r.t0 = t0; r.t1 = t1;
g = run.gt;
in = g.t >= t0 & g.t <= t1;
i0 = find(in, 1);
pf = g.state.p_feet;                         % N x 3 x 4
d = pf(in, 1:2, :) - pf(i0, 1:2, :);
r.slip = max(sqrt(sum(d .^ 2, 2)), [], 'all');
pb = g.state.p_WB(in, 1:2) - g.state.p_WB(i0, 1:2);
r.drift = max(vecnorm(pb, 2, 2));
o = metrics.runOutcome(run);
r.fall = o.fall && o.fallTime >= t0 && o.fallTime <= t1;
moved = max(r.slip, r.drift);
r.pass.scn03 = r.tScan <= 10;
r.pass.scn06 = moved < 0.02 && ~r.fall;
r.should.scn03 = r.tScan <= 5;
r.should.scn06 = moved < 0.01 && ~r.fall;
end