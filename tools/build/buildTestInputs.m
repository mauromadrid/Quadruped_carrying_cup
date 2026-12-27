function buildTestInputs()
%BUILDTESTINPUTS Give models/test/test_inputs.slx its push schedule.
%   faults.push_wrench follows S_push in the model workspace (10 rows
%   [t_start duration fx fy fz mx my mz], zero rows unused), which
%   makeSimInput sets from cfg.push. The scenario stays the constant S_scenario.
mdl = 'test_inputs';
load_system(mdl);
ws = get_param(mdl, 'ModelWorkspace');
if ~contains(ws.MATLABCode, 'S_push')      % the workspace is generated from this code
    ws.MATLABCode = [strtrim(ws.MATLABCode) newline 'S_push = zeros(10, 8);' newline];
    ws.reload;
    save_system(mdl);
end
if ~isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'PushSchedule')), return, end
delete_line(mdl, 'const_faults/1', 'faults/1');
set_param([mdl '/const_faults'], 'Position', [120 110 220 130]);
add_block('simulink/Sources/Digital Clock', [mdl '/clock'], 'SampleTime', 'TS_CTRL', 'Position', [120 150 160 170]);
blk = [mdl '/PushSchedule'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', [290 100 420 180]);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = strjoin({'function f = fcn(f0, t)', ...
    '% sum of the pushes active at time t', ...
    'f = f0;', ...
    'w = zeros(6, 1);', ...
    'for k = 1:size(S_push, 1)', ...
    '    if S_push(k, 2) > 0 && t >= S_push(k, 1) - 1e-9 && t < S_push(k, 1) + S_push(k, 2) - 1e-9', ...
    '        w = w + S_push(k, 3:8)'';', ...
    '    end', ...
    'end', ...
    'f.push_wrench(:) = w;'}, newline);
p = Stateflow.Data(ch); p.Name = 'S_push'; p.Scope = 'Parameter';
o = ch.find('-isa', 'Stateflow.Data', 'Name', 'f'); o.DataType = 'Bus: FaultBus';
i0 = ch.find('-isa', 'Stateflow.Data', 'Name', 'f0'); i0.DataType = 'Bus: FaultBus';
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = 'TS_CTRL';
add_line(mdl, 'const_faults/1', 'PushSchedule/1');
add_line(mdl, 'clock/1', 'PushSchedule/2');
add_line(mdl, 'PushSchedule/1', 'faults/1');
save_system(mdl);
end
