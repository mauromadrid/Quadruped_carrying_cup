function [run, r, o] = keepUpRun(stopTime, opts)
%KEEPUPRUN Fun task L1: the robot stands and keeps a ball bouncing on the paddle.
%   [run, r] = keepUpRun(20) simulates the real plant with the paddle in the
%   gripper, the ball dropped over the paddle at opts.Drop s, Perception REAL
%   (ball EKF from the stereo detections), Planning REAL (keep-up planner)
%   and controller D (or W), with the mission stub in TABLE_TENNIS, gait
%   STAND, strike enabled. r = metrics.ballOutcome(run).
arguments
    stopTime (1,1) double
    opts.Controller (1,:) char {mustBeMember(opts.Controller, {'D', 'W'})} = 'D'
    opts.Drop (1,1) double = 2.0         % s, ball dropped (the arm deploys first)
    opts.Save (1,1) logical = true       % store the run in results/runs (saveRun)
    opts.Name (1,:) char = ''            % its name, default from the settings
    opts.Rebuild (1,:) char {mustBeMember(opts.Rebuild, {'auto', 'force', 'off'})} = 'auto'
end
ensurePlant();                     % the first flight of a fresh clone builds the plant
cfg = defaultCfg();
cfg.plant = 'SIM'; cfg.controller = opts.Controller; cfg.planning = 'REAL';
cfg.perception = 'REAL'; cfg.mission = 'STUB';
cfg.stopTime = stopTime;
cfg.paddleHeld = true;
cfg.ballDrop = opts.Drop;
if ~strcmp(opts.Rebuild, 'off')
    mdls = {['control_' opts.Controller], 'planning', 'perception'};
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
       .setBlockParameter('b2z1_top/Planning/REAL', 'SimulationMode', 'Accelerator') ...
       .setBlockParameter('b2z1_top/Perception/REAL', 'SimulationMode', 'Accelerator');
m = stubData('MissionCmdBus');
m.mode = MissionMode.TABLE_TENNIS;
m.gait = GaitType.STAND;
m.goal_pose = [0; 0; 0.55; 0];
m.speed_scale = 1;
m.ee_task = EeTask.STRIKE;
m.grasp_target = ObjectId.PADDLE;
m.strike_enable = true;
m.target_zone = int32(-1);         % keep-up, not returns
load_system('mission_stub');
in = in.setVariable('S_mission', m, 'Workspace', 'mission_stub');
o = sim(in);
run = metrics.loadRun(o);
r = metrics.ballOutcome(run);
if opts.Save
    name = opts.Name;
    if isempty(name), name = ['keepup_' opts.Controller]; end
    cfg.run = opts;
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
stampFile = fullfile(projectRoot(), 'work', ['paramsStamp_' mdl '.mat']);
stale = true;
if isfile(stampFile)
    s = load(stampFile, 'txt');
    stale = ~strcmp(s.txt, txt);
end
end
