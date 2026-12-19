function [R, run] = stairCupRun(direction, seed, opts)
%STAIRCUPRUN One S17 flight with the cup and controller W on a randomised scenario (CUP-01/02).
%   R = stairCupRun('up', 3) climbs, stairCupRun('down', 3) descends, with the
%   conditions of set R seed 3 (friction, uneven steps, payload, start error,
%   sensor noise); seed 0 is nominal. The run is stored by walkRun.
%   R.success: no fall, no spill, all feet on the far landing at the end.
%   Also the CUP-04..06 and stair (STR) results, judged on the true uneven stairs.
arguments
    direction (1,:) char {mustBeMember(direction, {'up', 'down'})}
    seed (1,1) double {mustBeInteger, mustBeInRange(seed, 0, 20)}
    opts.StateSource (1,:) char = 'GT'
    opts.StopTime (1,1) double = 48
end
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = seed;
scn = makeScenario(cfg);
env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
args = {'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W', 'CupHeld', true, 'Seed', seed, ...
    'StateSource', opts.StateSource, 'Name', sprintf('S17_%s_W_%s_cup_seed%d', direction, opts.StateSource, seed)};
if strcmp(direction, 'up')
    [run, r] = walkRun('CRAWL', 3.0, opts.StopTime, args{:});
else
    [run, r] = walkRun('CRAWL', 0.3, opts.StopTime, args{:}, 'Start', [3.2 0 env.top(end) pi], 'GoalYaw', pi);
end
R.direction = direction; R.seed = seed; R.mu = scn.mu;
x = squeeze(run.gt.state.p_feet(end, 1, :)); z = squeeze(run.gt.state.p_feet(end, 3, :));
if strcmp(direction, 'up')
    R.arrived = all(x > env.x0(end)) && all(z > env.top(end) - 0.02);
else
    R.arrived = all(x < env.x0(2));
end
R.fall = r.fall; R.fallTime = r.fallTime; R.fallCause = r.fallCause; R.spill = r.spill; R.spillTime = r.spillTime;
R.success = R.arrived && ~r.fall && ~r.spill;
m = metrics.spillMargin(run); w = metrics.waiterError(run); c = metrics.cupTracking(run); s = metrics.stairRun(run, env);
R.margin = m.value; R.angleRms = rad2deg(w.rms); R.angleMax = rad2deg(w.max); R.cupPos = c.rms;
R.strMust = s.pass.must; R.nosing = s.minNosing; R.riser = s.minRiser; R.torque = s.torqueRatio; R.speed = s.speedRatio;
R.roll = rad2deg(s.maxRoll); R.limitHits = s.limitHits; R.swingHits = s.swingHits; R.timePerRiser = s.timePerRiser;
fprintf('SEED %2d %-4s mu %.2f | success %d (arrived %d fall %d %s %.1f spill %d) | margin %.2f | angle %.1f/%.1f deg | cup %.1f mm | STR must %d nosing %.3f riser %.3f torque %.2f speed %.2f roll %.1f limit %d swing %d %.2f s/riser\n', ...
    seed, direction, R.mu, R.success, R.arrived, R.fall, R.fallCause, R.fallTime, R.spill, R.margin, R.angleRms, R.angleMax, 1e3 * R.cupPos, ...
    R.strMust, R.nosing, R.riser, R.torque, R.speed, R.roll, R.limitHits, R.swingHits, R.timePerRiser);
end
