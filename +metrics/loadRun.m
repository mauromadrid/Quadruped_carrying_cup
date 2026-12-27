function run = loadRun(simOut)
%LOADRUN Convert a simulation's logsout into the run struct read by +metrics.
%   run = metrics.loadRun(simOut) returns one field per log name of the
%   interface contracts (section 8): gt, est, cup_est, cmd, diag, mission, ...
%   Each is a struct with a time vector t (N x 1) and one array per bus
%   element with TIME AS THE FIRST DIMENSION:
%     scalar  -> N x 1,   vector [n] -> N x n,   matrix [r c] -> N x r x c.
%   Nested buses (gt.state, gt.cup) become nested structs.
%   simOut may also be a Simulink.SimulationData.Dataset.
if isa(simOut, 'Simulink.SimulationOutput')
    ds = simOut.logsout;
else
    ds = simOut;
end
run = struct();
for k = 1:ds.numElements
    el = ds.getElement(k);
    name = el.Name;
    [s, t] = convertNode(el.Values);
    if ~isstruct(s)              % plain signal, e.g. plant_mass
        s = struct('value', s);
    end
    s.t = t;
    run.(name) = s;
end
end

function [out, t] = convertNode(node)
t = [];
if isa(node, 'timeseries')
    out = timeFirst(node);
    t = node.Time(:);
    return
end
out = struct();
f = fieldnames(node);
for k = 1:numel(f)
    [v, tk] = convertNode(node.(f{k}));
    out.(f{k}) = v;
    if isempty(t), t = tk; end
end
end

function d = timeFirst(ts)
d = ts.Data;
n = numel(ts.Time);
if ts.IsTimeFirst
    return
end
% Time is the last dimension: move it to the front.
nd = ndims(d);
if size(d, nd) ~= n && n == 1
    d = reshape(d, [1 size(d)]);
    return
end
d = permute(d, [nd 1:nd-1]);
% Column-vector signals logged as [n 1 N] become N x n.
sz = size(d);
if numel(sz) == 3 && sz(3) == 1
    d = reshape(d, sz(1), sz(2));
end
end
