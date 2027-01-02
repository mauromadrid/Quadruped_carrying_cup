function [run, r, o] = walkRun(gait, goalX, stopTime, opts)
%WALKRUN Simulate controller D (or W, 'Controller','W') walking toward [goalX 0] (fixed mission) or the real Mission.
%   [run, r] = walkRun('TROT', 2, 8) uses the real plant, planning REAL,
%   controller D and the mission stub set to WALK with the given gait.
%   walkRun(.., 'Mission', 'REAL', 'Perception', 'REAL') runs the Mission chart
%   (STAND -> SCAN -> WALK to missionParams goal; gait and goalX unused).
%   r = metrics.runOutcome(run). Used by tWalkD and for tuning.
arguments
    gait (1,:) char
    goalX (1,1) double
    stopTime (1,1) double
    opts.Mission (1,:) char = 'STUB'
    opts.MissionStart (1,:) char {mustBeMember(opts.MissionStart, {'STAND', 'TOP', 'PADDLE'})} = 'STAND'   % TOP: starts on the top landing with the cup, PADDLE: at the paddle's pick-up
    opts.EstErr (1,4) double = [0 0 0 0]   % [x y z yaw] m, rad: the EKF starts this far off
    opts.PaddleSlip (1,1) double = 0       % the handle slips out of the first closings of the gripper
    opts.Perception (1,:) char = 'STUB'
    opts.Env (1,:) char = 'FLAT'
    opts.Rebuild (1,:) char {mustBeMember(opts.Rebuild, {'auto', 'force', 'off'})} = 'auto'
    opts.ModelParams (1,:) cell = {}       % extra top-model parameters, name/value pairs
    opts.Start (1,:) double = []           % [x y z yaw] start pose (z = ground under it), default from the scenario
    opts.GoalYaw (1,1) double = 0          % rad, goal heading (mission stub)
    opts.Controller (1,:) char {mustBeMember(opts.Controller, {'D', 'W', 'L'})} = 'D'
    opts.StateSource (1,:) char {mustBeMember(opts.StateSource, {'GT', 'EKF'})} = 'GT'
    opts.NoiseSeed (1,1) double = -1      % >= 0: sensor noise on with this seed
    opts.Seed (1,1) double = 0             % 1..20: randomised scenario (set R, makeScenario) with sensor noise
    opts.Push (:,8) double = zeros(0, 8)   % pushes on the trunk, rows [t_start duration fx fy fz mx my mz], world axes
    opts.Mu (1,1) double = NaN             % friction coefficient, default from the scenario
    opts.CupHeld (1,1) logical = false     % cup with water in the gripper
    opts.CupPick (1,1) logical = false     % cup on the pedestal, picked up by the mission (CUP-08)
    opts.Balls (1,1) double = 0            % balls from the launcher once the robot stands at the table (mission)
    opts.Carry (1,1) logical = true        % with the cup: arm task CARRY_CUP (false: fixed posture)
    opts.Save (1,1) logical = true         % store the run in results/runs (saveRun)
    opts.Name (1,:) char = ''              % its name, default from the settings
    opts.Watch (1,1) logical = false       % open the top model and the Simulation Data Inspector first
end
ensurePlant();                     % the first flight of a fresh clone builds the plant
cfg = defaultCfg();
cfg.plant = 'SIM'; cfg.controller = opts.Controller; cfg.planning = 'REAL'; cfg.mission = opts.Mission;
cfg.stopTime = stopTime; cfg.missionStart = opts.MissionStart;
cfg.perception = opts.Perception; cfg.env = opts.Env;
cfg.stateSource = opts.StateSource; cfg.estErr = opts.EstErr; cfg.paddleSlip = opts.PaddleSlip;
cfg.cupHeld = opts.CupHeld;
cfg.push = opts.Push;
if ~isnan(opts.Mu), cfg.scenario.mu = opts.Mu; end
cfg.cupPick = opts.CupPick; cfg.launch.n = opts.Balls;
if opts.NoiseSeed >= 0, cfg.noise = true; cfg.seed = opts.NoiseSeed; end
if opts.Seed > 0, cfg.noise = true; cfg.seed = opts.Seed; end
if ~isempty(opts.Start)
    start = opts.Start(:);
    if opts.Seed > 0                       % keep the seed's start error around the given pose
        offset = makeScenario(cfg).start_pose(:);
        start([1 2 4]) = start([1 2 4]) + offset([1 2 4]);
    end
    cfg.scenario.start_pose = start;
end
% The owner models read their parameters from *Params.m / *Init.m in the model
% workspace; a change there is not seen by the up-to-date check. 'auto' rebuilds
% a model only when those files differ from the ones of its last forced build
% (stamp in work/), 'force' always rebuilds (about 2 min), 'off' never.
if ~strcmp(opts.Rebuild, 'off')
    mdls = {['control_' opts.Controller], 'planning'};
    if strcmp(opts.StateSource, 'EKF'), mdls{end + 1} = 'estimation'; end
    if strcmp(opts.Perception, 'REAL'), mdls{end + 1} = 'perception'; end
    if strcmp(opts.Mission, 'REAL'), mdls{end + 1} = 'mission'; end
    for k = 1:numel(mdls)
        [stale, stampFile, txt] = paramsStale(mdls{k});
        if strcmp(opts.Rebuild, 'force') || stale
            load_system(mdls{k});
            evalc('slbuild(mdls{k}, ''ModelReferenceSimTarget'', ''UpdateThisModelReferenceTarget'', ''Force'')');
            save(stampFile, 'txt');
        end
    end
end
in = makeSimInput(cfg);
in = in.setBlockParameter(['b2z1_top/Control/' opts.Controller], 'SimulationMode', 'Accelerator') ...
       .setBlockParameter('b2z1_top/Planning/REAL', 'SimulationMode', 'Accelerator');
if strcmp(opts.StateSource, 'EKF')
    in = in.setBlockParameter('b2z1_top/StateSource/EKF', 'SimulationMode', 'Accelerator');
end
if strcmp(opts.Perception, 'REAL')
    in = in.setBlockParameter('b2z1_top/Perception/REAL', 'SimulationMode', 'Accelerator');
end
if strcmp(opts.Mission, 'REAL')
    in = in.setBlockParameter('b2z1_top/Mission/REAL', 'SimulationMode', 'Accelerator');
end
if strcmp(opts.Mission, 'STUB')
    m = stubData('MissionCmdBus');
    m.mode = MissionMode.WALK;
    m.gait = GaitType.(gait);
    if strcmp(opts.Controller, 'L'), m.gait = GaitType.LEARNED; end
    m.goal_pose = [goalX; 0; 0.55; opts.GoalYaw];
    m.speed_scale = 1;
    if opts.CupHeld && opts.Carry, m.ee_task = EeTask.CARRY_CUP; end
    load_system('mission_stub');
    in = in.setVariable('S_mission', m, 'Workspace', 'mission_stub');
end
if ~isempty(opts.ModelParams)
    % The shared config set lives in interfaces.sldd and setModelParameter
    % does not reach it: change it in memory and discard afterwards.
    dd = Simulink.data.dictionary.open('interfaces.sldd');
    e = getEntry(getSection(dd, 'Configurations'), 'b2z1_config');
    cs = getValue(e);
    for k = 1:2:numel(opts.ModelParams), set_param(cs, opts.ModelParams{k}, opts.ModelParams{k + 1}); end
    setValue(e, cs);
    cleanDD = onCleanup(@() discardChanges(dd));
end
if opts.Watch, open_system('b2z1_top'); Simulink.sdi.view; end
o = sim(in);
run = metrics.loadRun(o);
r = metrics.runOutcome(run);
if opts.Save
    name = opts.Name;
    if isempty(name)
        parts = {lower(gait), opts.Controller, opts.Env, opts.StateSource};
        if strcmp(opts.Mission, 'REAL'), parts{1} = 'mission'; end
        if opts.CupHeld, parts{end + 1} = 'cup'; end
        if opts.CupPick, parts{end + 1} = 'pick'; end
        if opts.NoiseSeed >= 0, parts{end + 1} = sprintf('noise%d', opts.NoiseSeed); end
        if opts.Seed > 0, parts{end + 1} = sprintf('seed%d', opts.Seed); end
        name = strjoin(parts, '_');
    end
    cfg.run = opts; cfg.run.gait = gait; cfg.run.goalX = goalX;
    saveRun(run, r, cfg, name);
end
end

function [stale, stampFile, txt] = paramsStale(mdl)
% Text of the model's *Params.m and *Init.m against the stamp of its last build.
d = fileparts(which([mdl '.slx']));
f = [dir(fullfile(d, '*Params.m')); dir(fullfile(d, '*Init.m'))];
txt = '';
for k = 1:numel(f), txt = [txt, fileread(fullfile(f(k).folder, f(k).name))]; end %#ok<AGROW>
txt = [txt, fileread(which('defaultParams'))];      % shared values (table, ball) are built in too
if strcmp(mdl, 'control_L')                         % the learned weights as well
    for w = dir(fullfile(projectRoot(), 'models', 'rl', '*.mat'))'
        b = double(fileread(fullfile(w.folder, w.name))); txt = [txt, sprintf('%s %d %.0f', w.name, w.bytes, b * (1:numel(b))')]; %#ok<AGROW>
    end
end
stampFile = fullfile(projectRoot(), 'work', ['paramsStamp_' mdl '.mat']);
stale = true;
if isfile(stampFile)
    s = load(stampFile, 'txt');
    stale = ~strcmp(s.txt, txt);
end
end