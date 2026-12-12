function [run, r, o] = walkRun(gait, goalX, stopTime, opts)
%WALKRUN Simulate controller D walking toward [goalX 0] (fixed mission) or the real Mission.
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
    opts.Perception (1,:) char = 'STUB'
    opts.Env (1,:) char = 'FLAT'
    opts.Rebuild (1,1) logical = true
end
cfg = defaultCfg();
cfg.plant = 'SIM'; cfg.controller = 'D'; cfg.planning = 'REAL'; cfg.mission = opts.Mission;
cfg.stopTime = stopTime;
cfg.perception = opts.Perception; cfg.env = opts.Env;
% The owner models read their parameters from *Params.m in the model workspace;
% a change there is not seen by the up-to-date check, so rebuild them.
if opts.Rebuild
    mdls = {'control_D', 'planning'};
    if strcmp(opts.Perception, 'REAL'), mdls{end + 1} = 'perception'; end
    if strcmp(opts.Mission, 'REAL'), mdls{end + 1} = 'mission'; end
    for k = 1:numel(mdls)
        load_system(mdls{k});
        evalc('slbuild(mdls{k}, ''ModelReferenceSimTarget'', ''UpdateThisModelReferenceTarget'', ''Force'')');
    end
end
in = makeSimInput(cfg);
in = in.setBlockParameter('b2z1_top/Control/D', 'SimulationMode', 'Accelerator') ...
       .setBlockParameter('b2z1_top/Planning/REAL', 'SimulationMode', 'Accelerator');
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
    m.goal_pose = [goalX; 0; 0.55; 0];
    m.speed_scale = 1;
    load_system('mission_stub');
    in = in.setVariable('S_mission', m, 'Workspace', 'mission_stub');
end
o = sim(in);
run = metrics.loadRun(o);
r = metrics.runOutcome(run);
end