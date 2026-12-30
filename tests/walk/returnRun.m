function [run, r, o] = returnRun(nBalls, opts)
%RETURNRUN Fun task L2 to L4: the robot returns balls from the launcher.
%   [run, r] = returnRun(10, 'Seed', 1) simulates the real plant with the
%   paddle in the gripper, the table and nBalls launched balls (cfg.launch:
%   4 to 6 m/s, aim +-10 cm), Perception REAL (ball EKF), Planning REAL
%   (returnPlan) and controller W, with the mission stub in TABLE_TENNIS, gait
%   STAND. r = metrics.ballReturns(run). Seed 0: set N; 1 to 20: set R.
%   'Side', 0.5: launcher line varied by +-0.5 m (FUN-03). 'Zone', 1 or 2:
%   aim at the left or right half (FUN-04).
arguments
    nBalls (1,1) double = 10
    opts.Seed (1,1) double = 0
    opts.Controller (1,:) char {mustBeMember(opts.Controller, {'D', 'W'})} = 'W'
    opts.StateSource (1,:) char {mustBeMember(opts.StateSource, {'GT', 'EKF'})} = 'GT'
    opts.Zone (1,1) double = 0
    opts.Aim (1,:) double = []            % [m behind the near table edge, m left of the centre line]: aim there
    opts.Side (1,1) double = 0.10
    opts.From (1,1) double = 0            % m, nozzle +- to the side: angled balls
    opts.Spin (1,3) double = [0 0 0]      % rad/s, spin +- about x y z of the play frame
    opts.Speed (1,2) double = [4 6]       % m/s
    opts.Dt (1,1) double = 2.0
    opts.T0 (1,1) double = 2.5            % s, first ball
    opts.EstErr (1,4) double = [0 0 0 0]  % [x y z yaw] m, rad: the EKF starts this far off (corrected by tableFix)
    opts.Save (1,1) logical = true
    opts.Name (1,:) char = ''
    opts.Rebuild (1,:) char {mustBeMember(opts.Rebuild, {'auto', 'force', 'off'})} = 'auto'
end
ensurePlant();
cfg = defaultCfg();
cfg.plant = 'SIM'; cfg.controller = opts.Controller; cfg.planning = 'REAL';
cfg.perception = 'REAL'; cfg.mission = 'STUB'; cfg.stateSource = opts.StateSource;
cfg.seed = opts.Seed; cfg.noise = opts.Seed > 0;
cfg.paddleHeld = true;
cfg.launch.n = nBalls; cfg.launch.side = opts.Side; cfg.launch.from = opts.From; cfg.launch.speed = opts.Speed; cfg.launch.dt = opts.Dt; cfg.launch.t0 = opts.T0; cfg.estErr = opts.EstErr; cfg.launch.spin = opts.Spin;
cfg.stopTime = cfg.launch.t0 + nBalls * cfg.launch.dt;
fr = defaultParams().table.frame;                    % the robot stands in the table's play frame, with the seed's start offset
s0 = makeScenario(cfg).start_pose(:); Rf = playFrame(struct('frame', fr));
cfg.scenario.start_pose = [fr(1:2)' + Rf(1:2, 1:2) * s0(1:2); s0(3); fr(3) + s0(4)];
if ~strcmp(opts.Rebuild, 'off')
    mdls = {['control_' opts.Controller], 'planning', 'perception'};
    if strcmp(opts.StateSource, 'EKF'), mdls{end + 1} = 'estimation'; end
    for k = 1:numel(mdls), rebuildIfStale(mdls{k}, strcmp(opts.Rebuild, 'force')); end
end
in = makeSimInput(cfg);
blk = {['Control/' opts.Controller], 'Planning/REAL', 'Perception/REAL'};
if strcmp(opts.StateSource, 'EKF'), blk{end + 1} = 'StateSource/EKF'; end
for k = 1:numel(blk)
    in = in.setBlockParameter(['b2z1_top/' blk{k}], 'SimulationMode', 'Accelerator');
end
m = stubData('MissionCmdBus');
m.mode = MissionMode.TABLE_TENNIS;
m.gait = GaitType.STAND;
m.goal_pose = [fr(1); fr(2); 0.55; fr(3)];
m.speed_scale = 1;
m.ee_task = EeTask.STRIKE;
m.grasp_target = ObjectId.PADDLE;
m.strike_enable = true;
m.target_zone = int32(opts.Zone);
if ~isempty(opts.Aim), m.target_zone = int32(3); m.aim_point = opts.Aim(:); end
load_system('mission_stub');
in = in.setVariable('S_mission', m, 'Workspace', 'mission_stub');
tw = tic;
o = sim(in);
run = metrics.loadRun(o);
r = metrics.ballReturns(run);
fprintf('returnRun seed %d, %s, %s: %d of %d returned, %.0f s wall clock\n  %s\n', opts.Seed, opts.Controller, opts.StateSource, nnz(r.returned), r.n, toc(tw), strjoin(r.why, ' '));
fprintf('  FUN-05 100 ms ahead: median %.1f mm, max %.1f mm; FUN-06: foot slip %.1f mm, pass %d\n', 1000 * median(r.err100, 'omitnan'), 1000 * max(r.err100), 1000 * r.slip, r.pass.fun06);
if opts.Save
    name = opts.Name;
    if isempty(name), name = sprintf('returns_%s_%s_seed%d', opts.Controller, opts.StateSource, opts.Seed); end
    cfg.run = opts;
    saveRun(run, r, cfg, name);
end
end

function rebuildIfStale(mdl, force)
% Simulink does not notice a changed *Params.m or *Init.m (same stamp files as walkRun).
d = fileparts(which([mdl '.slx']));
f = [dir(fullfile(d, '*Params.m')); dir(fullfile(d, '*Init.m'))];
txt = '';
for k = 1:numel(f), txt = [txt, fileread(fullfile(f(k).folder, f(k).name))]; end %#ok<AGROW>
txt = [txt, fileread(which('defaultParams'))];      % shared values (table, ball) are built in too
file = fullfile(projectRoot(), 'work', ['paramsStamp_' mdl '.mat']);
if ~force && isfile(file)
    s = load(file, 'txt');
    if strcmp(s.txt, txt), return, end
end
load_system(mdl);
evalc('slbuild(mdl, ''ModelReferenceSimTarget'', ''UpdateThisModelReferenceTarget'', ''Force'')');
save(file, 'txt');
end
