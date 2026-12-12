function blk = addMatlabFunction(mdl, name, pos, lines, types, ts, params)
%ADDMATLABFUNCTION Add a MATLAB Function block from code lines.
%   types: {dataName, 'Bus: X'; ...} sets data types of inputs/outputs.
%   ts: sample time expression ('' = inherited). params: names of
%   non-tunable parameters resolved from the model workspace.
blk = [mdl '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = strjoin(lines, newline);
for k = 1:numel(params)
    p = Stateflow.Data(ch);
    p.Name = params{k};
    p.Scope = 'Parameter';
    p.Tunable = false;
end
for k = 1:size(types, 1)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', types{k, 1});
    d.DataType = types{k, 2};
end
if ~isempty(ts)
    ch.ChartUpdate = 'DISCRETE';
    ch.SampleTime = ts;
end
end