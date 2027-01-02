function [R, run] = paddleRun(start, err, opts)
%PADDLERUN Only the paddle's pick-up, from where a mission left the robot (about 20 s of simulation).
%   R = paddleRun([x y yaw], [ex ey ez eyaw]): the robot stands at [x y yaw] and the
%   estimator believes it is that much off (m, rad), as after the stairs
%   (docs/analysis/paddle-starts.csv). Real plant, estimated state, controller W, the
%   Mission chart from PICK_PADDLE on (cfg.missionStart 'PADDLE'). 'Slip', 1: the handle
%   slips out of the gripper once, so the robot has to notice and try again.
%   R.held: the paddle is in the hand at the end (ground truth); R.tries: closings of the
%   gripper; R.miss: hand to handle at the first closing (m); R.tHeld: s after the start
%   of the pick-up; R.tDone: when the mission went on; R.lastMode.
arguments
    start (1,3) double = [-0.12 0 0]
    err (1,4) double = [0 0 0 0]
    opts.Slip (1,1) double = 0
    opts.Seed (1,1) double = 0          % sensor noise and the scenario of this seed
    opts.StopTime (1,1) double = 19
    opts.Name (1,:) char = 'paddle'
end
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = opts.Seed;
off = makeScenario(cfg).start_pose(:)' * double(opts.Seed > 0);      % walkRun adds the seed's start error: not wanted here
[run, r] = walkRun('CRAWL', 3.0, opts.StopTime, 'Env', 'S17', 'Mission', 'REAL', 'MissionStart', 'PADDLE', 'Perception', 'REAL', 'Controller', 'W', ...
    'CupPick', true, 'StateSource', 'EKF', 'Seed', opts.Seed, 'Start', [start(1:2) - off(1:2), 0, start(3) - off(4)], 'EstErr', err, 'PaddleSlip', opts.Slip, 'Name', opts.Name);
g = run.gt; t = double(g.t); md = double(run.mission.mode); tm = double(run.mission.t);
h = defaultParams().paddle.stand(1:3);
t0 = tm(find(md == double(MissionMode.PICK_PADDLE), 1));
c = double(g.state.gripper_q) < defaultParams().cup.grip_closed; near = vecnorm(double(g.state.p_tcp) - h, 2, 2) < 0.1;
k = find(c(2:end) & ~c(1:end-1) & near(2:end)) + 1;
R.tries = numel(k); R.miss = NaN; if ~isempty(k), R.miss = norm(double(g.state.p_tcp(k(1), :)) - h); end
held = double(g.state.held_object) == double(ObjectId.PADDLE);
R.held = held(end); R.tHeld = NaN; if any(held), R.tHeld = t(find(held, 1)) - t0; end
j = find(md ~= double(MissionMode.PICK_PADDLE) & tm > t0, 1);
R.tDone = NaN; R.lastMode = char(MissionMode(int32(md(end)))); if ~isempty(j), R.tDone = tm(j) - t0; end
R.fall = r.fall;
fprintf('PADDLE %s | held %d | closings %d | first %.1f mm from the handle | in the hand after %.1f s, done after %.1f s | fall %d | last mode %s\n', ...
    opts.Name, R.held, R.tries, 1e3 * R.miss, R.tHeld, R.tDone, R.fall, R.lastMode);
end
