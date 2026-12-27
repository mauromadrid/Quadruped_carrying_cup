function r = solveTimes(run, opts)
%SOLVETIMES NFR-04 controller solve times from ControlDiagBus (run.diag).
%   r = metrics.solveTimes(run): MPC and whole-body QP solve times of
%   controller W, measured inside the controller (tic/toc around each solve)
%   and logged in diag.mpc_solve_time / diag.qp_solve_time. Per the
%   interface contract (section 8) NFR-04 is the one metric read from the
%   controller's own diagnostics rather than ground truth.
%   r.mpcP95, r.qpP95, r.mpcMedian, r.qpMedian, r.mpcMax, r.qpMax (s),
%   r.qpFailures (qp_status <= 0 samples after opts.Skip),
%   r.pass.must  (MPC p95 <= 10 ms and QP p95 <= 2 ms),
%   r.pass.should (MPC p95 <= 5 ms and QP p95 <= 1 ms).
%   opts.Skip (s, default 0.1) leaves out the start, before the first MPC
%   solve reaches the QP.
arguments
    run (1,1) struct
    opts.Skip (1,1) double = 0.1
end
d = run.diag;
k = d.t >= opts.Skip;
tm = d.mpc_solve_time(k);
tq = d.qp_solve_time(k);
% the MPC runs slower than diag is logged: count each solve once
tm = tm([true; diff(tm(:)) ~= 0]);
r.mpcMedian = medianOr(tm); r.mpcP95 = p95(tm); r.mpcMax = maxOr(tm);
r.qpMedian = medianOr(tq); r.qpP95 = p95(tq); r.qpMax = maxOr(tq);
r.qpFailures = nnz(d.qp_status(k) <= 0);
ok = ~isempty(tm) && ~isempty(tq) && any(tm > 0);
r.pass.must = ok && r.mpcP95 <= 0.010 && r.qpP95 <= 0.002;
r.pass.should = ok && r.mpcP95 <= 0.005 && r.qpP95 <= 0.001;
end

function v = p95(x)
x = sort(x(:));
if isempty(x), v = NaN; return, end
v = x(max(1, ceil(0.95 * numel(x))));
end

function v = medianOr(x)
if isempty(x), v = NaN; else, v = median(x); end
end

function v = maxOr(x)
if isempty(x), v = NaN; else, v = max(x); end
end
