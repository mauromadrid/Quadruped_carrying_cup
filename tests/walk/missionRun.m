function [R, run] = missionRun(seed, opts)
%MISSIONRUN The whole mission on the S17 course (MIS-01, CUP-08): the Mission chart
%   scans, walks to the pedestal, picks the cup up with the wrist camera and
%   climbs the stairs with it, controller W, ground-truth state by default.
%   R = missionRun(0) nominal; missionRun(3) set R seed 3 (pedestal pose,
%   stairs, friction, payload, start error, sensor noise). The run is stored
%   by walkRun. R.picked: the grasp latched (ground truth); R.success: picked,
%   no fall, no spill, all feet on the top landing at the end, mission DONE.
arguments
    seed (1,1) double {mustBeInteger, mustBeInRange(seed, 0, 20)} = 0
    opts.StateSource (1,:) char = 'GT'
    opts.StopTime (1,1) double = 90
    opts.Start (1,4) double = [-0.6 0 0 0]
end
p = defaultParams();
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = seed;
scn = makeScenario(cfg);
env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
[run, r] = walkRun('CRAWL', 3.0, opts.StopTime, 'Env', 'S17', 'Mission', 'REAL', 'Perception', 'REAL', ...
    'Controller', 'W', 'CupPick', true, 'Seed', seed, 'Start', opts.Start, 'StateSource', opts.StateSource, ...
    'Name', sprintf('S17_mission_W_%s_seed%d', opts.StateSource, seed));
g = run.gt;
R.seed = seed;
R.picked = any(g.cup.active);
k = find(g.cup.active, 1);
R.tPick = NaN; if ~isempty(k), R.tPick = double(g.t(k)); end
x = squeeze(g.state.p_feet(end, 1, :)); z = squeeze(g.state.p_feet(end, 3, :));
R.arrived = all(x > env.x0(end)) && all(z > env.top(end) - 0.02);
R.fall = r.fall; R.spill = r.spill;
modes = enumeration('MissionMode');
R.lastMode = 'unknown';
if isfield(run, 'mission') && ~isempty(run.mission.mode)
    R.lastMode = char(MissionMode(run.mission.mode(end)));
end
R.success = R.picked && R.arrived && ~r.fall && ~r.spill && strcmp(R.lastMode, 'DONE');
m = metrics.spillMargin(run);
R.margin = m.value;
fprintf('MISSION seed %2d | success %d | picked %d at %.1f s | arrived %d fall %d spill %d | margin %.2f | last mode %s\n', ...
    seed, R.success, R.picked, R.tPick, R.arrived, R.fall, R.spill, R.margin, R.lastMode);
end