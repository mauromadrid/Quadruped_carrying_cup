function [R, run] = missionRun(seed, opts)
%MISSIONRUN The whole mission on the S17 course (MIS-01, CUP-08): the Mission chart
%   scans, walks to the pedestal, picks the cup up with the wrist camera,
%   climbs the stairs with it and walks back down backward, controller W, ground-truth state by default.
%   R = missionRun(0) nominal; missionRun(3) set R seed 3 (pedestal pose,
%   stairs, friction, payload, start error, sensor noise). The run is stored
%   by walkRun. R.picked: the grasp latched (ground truth); R.success: picked,
%   no fall, no spill, all feet on the top landing at some time (R.top) and back
%   on the floor at the end (R.arrived), the cup standing on its pedestal again
%   (R.placed), 70 % of the launcher's balls returned (R.returned), mission DONE. R.shinDepth: deepest shin
%   in the stairs (m), not part of R.success.
arguments
    seed (1,1) double {mustBeInteger, mustBeNonnegative} = 0
    opts.StateSource (1,:) char = 'GT'
    opts.StopTime (1,1) double = 175
    opts.Balls (1,1) double = 10           % returned after the paddle's pick-up (R.returned of R.nBalls)
    opts.Start (1,4) double = [-0.6 0 0 0]
    opts.Controller (1,:) char {mustBeMember(opts.Controller, {'W', 'L'})} = 'W'   % L: learned legs on the stairs
end
p = defaultParams();
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = seed;
scn = makeScenario(cfg);
env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
[run, r] = walkRun('CRAWL', 3.0, opts.StopTime, 'Env', 'S17', 'Mission', 'REAL', 'Perception', 'REAL', ...
    'Controller', opts.Controller, 'CupPick', true, 'Seed', seed, 'Start', opts.Start, 'Balls', opts.Balls, 'StateSource', opts.StateSource, ...
    'Name', sprintf('S17_mission_%s_%s_seed%d', opts.Controller, opts.StateSource, seed));
g = run.gt;
R.seed = seed;
R.picked = any(g.cup.active);
k = find(g.cup.active, 1);
R.tPick = NaN; if ~isempty(k), R.tPick = double(g.t(k)); end
x = squeeze(g.state.p_feet(:, 1, :)); z = squeeze(g.state.p_feet(:, 3, :));
top = all(x > env.x0(end), 2) & all(z > env.top(end) - 0.02, 2);
R.top = any(top);
R.tTop = NaN; if R.top, R.tTop = double(g.t(find(top, 1))); end
R.arrived = R.top && all(x(end, :) < env.x0(2));
R.fall = r.fall; R.spill = r.spill;
modes = enumeration('MissionMode');
R.lastMode = 'unknown';
if isfield(run, 'mission') && ~isempty(run.mission.mode)
    R.lastMode = char(MissionMode(run.mission.mode(end)));
end
sh = metrics.shinContact(run, env, 'After', 3);
R.shinDepth = sh.maxDepth;
ped = scn.pedestal_pose(:)'; pc = double(g.cup.p_cup(end, :));      % the cup back on its pedestal at the end, let go
R.placed = R.picked && ~g.cup.active(end) && abs(pc(3) - ped(3) - p.cup.grip_height) < 1e-3 && norm(pc(1:2) - ped(1:2)) < 0.1;
R.success = R.picked && R.placed && R.arrived && ~r.fall && ~r.spill && strcmp(R.lastMode, 'DONE');
b = metrics.ballReturns(run); R.nBalls = b.n; R.returned = nnz(b.returned); R.why = b.why;
R.success = R.success && b.n == opts.Balls && b.pass.fun02;
m = metrics.spillMargin(run);
R.margin = m.value;
fprintf('MISSION seed %2d | success %d | picked %d at %.1f s | top %d at %.1f s | arrived %d placed %d fall %d spill %d | margin %.2f | shin %.1f cm | returned %d of %d | last mode %s\n', ...
    seed, R.success, R.picked, R.tPick, R.top, R.tTop, R.arrived, R.placed, R.fall, R.spill, R.margin, 100 * R.shinDepth, R.returned, R.nBalls, R.lastMode);
end