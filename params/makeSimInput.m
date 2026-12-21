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
for k = 1:size(map, 1)
    in = in.setBlockParameter([model '/' map{k, 1}], 'LabelModeActiveChoice', cfg.(map{k, 2}));
end
scn = makeScenario(cfg);
testInputs = struct('STUB', 'test_inputs_stub', 'REAL', 'test_inputs');
load_system(testInputs.(cfg.testInputs));
in = in.setVariable('S_scenario', scn, 'Workspace', testInputs.(cfg.testInputs));
if strcmp(cfg.plant, 'SIM')
    blk = [model '/Plant/SIM'];
    in = in.setBlockParameter(blk, 'SimulationMode', cfg.plantMode);
    in = in.setBlockParameter(blk, 'ParameterArgumentValues', struct('RT', 'PLANT_RT'));
    in = in.setVariable('PLANT_RT', plantRun(scn, cfg.cupHeld, cfg.stopOnFall, struct('paddle', cfg.paddleHeld, 'ball_t0', cfg.ballDrop), struct('on', cfg.noise, 'seed', cfg.seed), isfield(cfg, 'cupPick') && cfg.cupPick), 'Workspace', model);
end
if strcmp(cfg.stateSource, 'EKF')
    % the estimator's world frame is the start pose, as on the robot
    in = in.setBlockParameter([model '/StateSource/EKF'], 'ParameterArgumentValues', struct('RT', 'EST_RT'));
    in = in.setVariable('EST_RT', struct('pose0', scn.start_pose(:)'), 'Workspace', model);
end
in = in.setModelParameter('StopTime', num2str(cfg.stopTime));
end
