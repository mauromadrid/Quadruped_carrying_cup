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
in = in.setModelParameter('StopTime', num2str(cfg.stopTime));
end
