function [R, run] = stairCupRun(direction, seed, opts)
%STAIRCUPRUN One S17 flight with the cup and controller W on a randomised scenario (CUP-01/02).
%   R = stairCupRun('up', 3) climbs, stairCupRun('down', 3) descends facing down,
%   stairCupRun('downback', 3) descends walking backward, with the
%   conditions of set R seed 3 (friction, uneven steps, payload, start error,
%   sensor noise); seed 0 is nominal. The run is stored by walkRun.
%   R.success: no fall, no spill, all feet on the far landing at the end.
%   Also the CUP-04..06 and stair (STR) results, judged on the true uneven stairs.
%   R.shinClear: no shin passed through the stairs (metrics.shinContact). It is not
%   part of R.success: without it the flight is not valid for a real robot.
arguments
    direction (1,:) char {mustBeMember(direction, {'up', 'down', 'downback'})}
    seed (1,1) double {mustBeInteger, mustBeInRange(seed, 0, 20)}
    opts.StateSource (1,:) char = 'GT'
    opts.StopTime (1,1) double = 48
    opts.Controller (1,:) char {mustBeMember(opts.Controller, {'W', 'L'})} = 'W'   % L: learned legs, only 'up'
end
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = seed;
scn = makeScenario(cfg);
env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
args = {'Env', 'S17', 'Perception', 'REAL', 'Controller', opts.Controller, 'CupHeld', true, 'Seed', seed, ...
    'StateSource', opts.StateSource, 'Name', sprintf('S17_%s_%s_%s_cup_seed%d', direction, opts.Controller, opts.StateSource, seed)};
if strcmp(direction, 'up')
    [run, r] = walkRun('CRAWL', 3.0, opts.StopTime, args{:});
else
    yaw = pi * strcmp(direction, 'down');
    [run, r] = walkRun('CRAWL', 0.3, opts.StopTime, args{:}, 'Start', [3.2 0 env.top(end) yaw], 'GoalYaw', yaw);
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
sh = metrics.shinContact(run, env, 'After', 3);
R.shinDepth = sh.maxDepth; R.shinClear = sh.pass;
R.margin = m.value; R.angleRms = rad2deg(w.rms); R.angleMax = rad2deg(w.max); R.cupPos = c.rms;
R.strMust = s.pass.must; R.nosing = s.minNosing; R.riser = s.minRiser; R.torque = s.torqueRatio; R.speed = s.speedRatio;
R.roll = rad2deg(s.maxRoll); R.limitHits = s.limitHits; R.swingHits = s.swingHits; R.timePerRiser = s.timePerRiser;
fprintf('SEED %2d %-8s mu %.2f | success %d (arrived %d fall %d %s %.1f spill %d) | margin %.2f | angle %.1f/%.1f deg | cup %.1f mm | STR must %d nosing %.3f riser %.3f torque %.2f speed %.2f roll %.1f limit %d swing %d %.2f s/riser | shin in stairs %.1f cm\n', ...
    seed, direction, R.mu, R.success, R.arrived, R.fall, R.fallCause, R.fallTime, R.spill, R.margin, R.angleRms, R.angleMax, 1e3 * R.cupPos, ...
    R.strMust, R.nosing, R.riser, R.torque, R.speed, R.roll, R.limitHits, R.swingHits, R.timePerRiser, 100 * R.shinDepth);
end
