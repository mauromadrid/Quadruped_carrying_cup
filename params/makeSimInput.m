function in = makeSimInput(cfg, model)
%MAKESIMINPUT Build a Simulink.SimulationInput for b2z1_top from a cfg struct.
%   in = makeSimInput(cfg) selects the variant choice of every slot without
%   modifying the saved model, so the result can go straight to sim or parsim.
arguments
    cfg (1,1) struct = defaultCfg()
    model (1,:) char = 'b2z1_top'
end
map = {'TestInputs', 'testInputs'; 'Plant', 'plant'; 'StateSource', 'stateSource'; ...
       'Perception', 'perception'; 'Mission', 'mission'; 'Planning', 'planning'; ...
       'RLResidual', 'rl'; 'Control', 'controller'};
in = Simulink.SimulationInput(model);
if isfield(cfg, 'push') && ~isempty(cfg.push), cfg.testInputs = 'REAL'; end
for k = 1:size(map, 1)
    in = in.setBlockParameter([model '/' map{k, 1}], 'LabelModeActiveChoice', cfg.(map{k, 2}));
end
scn = makeScenario(cfg);
testInputs = struct('STUB', 'test_inputs_stub', 'REAL', 'test_inputs');
load_system(testInputs.(cfg.testInputs));
in = in.setVariable('S_scenario', scn, 'Workspace', testInputs.(cfg.testInputs));
if isfield(cfg, 'push') && ~isempty(cfg.push)
    assert(size(cfg.push, 2) == 8 && size(cfg.push, 1) <= 10, 'cfg.push: up to 10 rows [t_start duration fx fy fz mx my mz]');
    pushes = zeros(10, 8); pushes(1:size(cfg.push, 1), :) = cfg.push;
    in = in.setVariable('S_push', pushes, 'Workspace', testInputs.(cfg.testInputs));
end
if strcmp(cfg.plant, 'SIM')
    blk = [model '/Plant/SIM'];
    in = in.setBlockParameter(blk, 'SimulationMode', cfg.plantMode);
    in = in.setBlockParameter(blk, 'ParameterArgumentValues', struct('RT', 'PLANT_RT'));
    in = in.setVariable('PLANT_RT', plantRun(scn, cfg.cupHeld, cfg.stopOnFall, struct('paddle', cfg.paddleHeld, 'ball_t0', cfg.ballDrop, 'slip', cfg.paddleSlip), struct('on', cfg.noise, 'seed', cfg.seed), isfield(cfg, 'cupPick') && cfg.cupPick), 'Workspace', model);
end
if strcmp(cfg.stateSource, 'EKF')
    % the estimator's world frame is the start pose, as on the robot
    in = in.setBlockParameter([model '/StateSource/EKF'], 'ParameterArgumentValues', struct('RT', 'EST_RT'));
    in = in.setVariable('EST_RT', struct('pose0', scn.start_pose(:)' + cfg.estErr), 'Workspace', model);
end
if strcmp(cfg.mission, 'REAL') && (strcmp(cfg.controller, 'L') || ~strcmp(cfg.missionStart, 'STAND'))
    P = missionParams();
    P.learned = double(strcmp(cfg.controller, 'L'));         % the policy walks up and down the stairs
    P.start_at_top = double(strcmp(cfg.missionStart, 'TOP'));
    P.start_at_paddle = double(strcmp(cfg.missionStart, 'PADDLE'));
    load_system('mission');
    in = in.setVariable('P', P, 'Workspace', 'mission');
end
in = in.setModelParameter('StopTime', num2str(cfg.stopTime));
end
