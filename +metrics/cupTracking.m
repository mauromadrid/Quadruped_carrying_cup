function r = cupTracking(run, params)
%CUPTRACKING CUP-06: cup position error against the planned cup reference.
%   r = metrics.cupTracking(run, params) compares the true cup position
%   (run.gt.cup.p_cup) with the planned TCP path (run.ee_ref, task CARRY_CUP),
%   interpolated to ground-truth times, while the cup is held.
%   r.rms, r.max (m), r.err, r.t; NaN if the cup is never carried.
%   r.pass.must / r.pass.should: RMS <= 5 / 2 cm.
arguments
    run (1,1) struct
    params (1,1) struct = defaultParams()
end
r = struct('rms', NaN, 'max', NaN, 'err', [], 't', [], 'pass', struct('must', false, 'should', false));
e = run.ee_ref;
on = double(e.task(:)) == double(EeTask.CARRY_CUP);
if nnz(on) < 2 || ~any(run.gt.cup.active(:)), return, end
te = e.t(on); t = run.gt.t(:);
use = logical(run.gt.cup.active(:)) & t >= te(1) & t <= te(end);
pRef = interp1(te, e.p(on, :), t(use));
r.t = t(use);
r.err = vecnorm(run.gt.cup.p_cup(use, :) - pRef, 2, 2);
r.rms = sqrt(mean(r.err.^2));
r.max = max(r.err);
L = params.levels.cup_pos;
r.pass.must = r.rms <= L.must;
r.pass.should = r.rms <= L.should;
end