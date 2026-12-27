function out = sliceRun(run, t0, t1)
%SLICERUN The ground truth of a run between two times, for metrics of one mission task.
%   out = metrics.sliceRun(run, t0, t1) returns a run with run.gt cut to
%   t0 <= t <= t1 (every field, nested ones too; time is not shifted). Other
%   logs are left out, except run.scenario, which runOutcome reads.
arguments
    run (1,1) struct
    t0 (1,1) double
    t1 (1,1) double
end
in = run.gt.t >= t0 & run.gt.t <= t1;
out.gt = cut(run.gt, in);
if isfield(run, 'scenario'), out.scenario = run.scenario; end
end

function s = cut(s, in)
f = fieldnames(s);
for k = 1:numel(f)
    v = s.(f{k});
    if isstruct(v)
        s.(f{k}) = cut(v, in);
    elseif size(v, 1) == numel(in)
        sz = size(v);
        s.(f{k}) = reshape(v(in, :), [nnz(in), sz(2:end)]);
    end
end
end
