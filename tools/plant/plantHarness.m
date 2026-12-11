function h = plantHarness(cmd, mode)
%PLANTHARNESS Open-loop harness around b2z1_plant: constant ActuatorCmdBus,
%   default ScenarioBus / FaultBus, gt and sensors logged.
%   h = plantHarness(cmd) builds work/b2z1_plant_harness.slx (not saved
%   into the repo) and returns its name. cmd: ActuatorCmdBus struct, e.g.
%   from standCmd(). mode: 'Accelerator' (default, compiled) | 'Normal'.
%   Model workspace variable PLANT_RT (plantRun.m) sets environment and cup.
arguments
    cmd (1,1) struct
    mode (1,:) char = 'Accelerator'
end
h = 'b2z1_plant_harness';
if bdIsLoaded(h), close_system(h, 0); end
load_system('b2z1_plant');
new_system(h);
set_param(h, 'DataDictionary', 'interfaces.sldd');
cref = Simulink.ConfigSetRef;
cref.Name = 'b2z1_configRef';
cref.SourceName = 'b2z1_config';
attachConfigSet(h, cref);
setActiveConfigSet(h, 'b2z1_configRef');

add_block('simulink/Ports & Subsystems/Model', [h '/plant'], 'ModelName', 'b2z1_plant', ...
    'Position', [300 40 500 400]);
set_param([h '/plant'], 'SimulationMode', mode, 'ParameterArgumentValues', struct('RT', 'PLANT_RT'));
src = {'cmd', 'ActuatorCmdBus', 'CMD'; 'scenario', 'ScenarioBus', 'SCN'; 'faults', 'FaultBus', 'FLT'};
for i = 1:3
    c = [h '/' src{i, 1}];
    add_block('simulink/Sources/Constant', c, 'Position', [80 40 + 80 * i 180 60 + 80 * i]);
    set_param(c, 'Value', src{i, 3}, 'OutDataTypeStr', ['Bus: ' src{i, 2}], 'SampleTime', 'TS_CTRL');
    add_line(h, [src{i, 1} '/1'], sprintf('plant/%d', i));
end
ph = get_param([h '/plant'], 'PortHandles');
outs = get_param([h '/plant'], 'OutputSignalNames');
for i = 1:numel(ph.Outport)
    t = [h '/term' num2str(i)];
    add_block('simulink/Sinks/Terminator', t, 'Position', [600 40 + 50 * i 620 54 + 50 * i]);
    l = add_line(h, ph.Outport(i), get_param(t, 'PortHandles').Inport);
    names = get_param([h '/plant'], 'OutputSignalNames'); %#ok<NASGU>
    nm = portName(i);
    if any(strcmp(nm, {'gt', 'sensors'}))
        set_param(l, 'Name', nm);
        Simulink.sdi.markSignalForStreaming(ph.Outport(i), 'on');
        set_param(ph.Outport(i), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', nm);
    end
end
hws = get_param(h, 'ModelWorkspace');
hws.assignin('CMD', cmd);
hws.assignin('PLANT_RT', plantRun());
hws.assignin('SCN', stubData('ScenarioBus'));
hws.assignin('FLT', stubData('FaultBus'));
save_system(h, fullfile(projectRoot(), 'work', [h '.slx']));
end

function n = portName(i)
outs = find_system('b2z1_plant', 'SearchDepth', 1, 'BlockType', 'Outport');
n = '';
for k = 1:numel(outs)
    if str2double(get_param(outs{k}, 'Port')) == i
        n = get_param(outs{k}, 'Name');
    end
end
end
