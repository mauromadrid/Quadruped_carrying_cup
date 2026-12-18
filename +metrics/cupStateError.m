function r = cupStateError(gt, est, opts)
%CUPSTATEERROR Cup state estimation error against ground truth.
%   r = metrics.cupStateError(gt, est) with gt = run.gt.cup and est =
%   run.cup_est (CupStateBus logs, time first). Each estimate sample is
%   compared with ground truth interpolated at its time. The estimate is what
%   is judged here, so this metric reads it; the reference is ground truth.
%   opts.skip (s, default 0.5): settling time after the start left out.
%   r.rmsAng, r.maxAng (rad, slosh angle error norm), r.rmsRate (rad/s),
%   r.rmsRise, r.maxRise (m, wall rise error), r.maxRiseTrue (m), r.marginEst,
%   r.marginTrue (lowest spill margin), r.rmsPos (m), r.rmsWaiter (rad),
%   r.t, r.dAng. NaN if the cup is never held.
arguments
    gt struct
    est struct
    opts.skip (1,1) double = 0.5
end
r = struct('rmsAng', NaN, 'maxAng', NaN, 'rmsRate', NaN, 'rmsRise', NaN, 'maxRise', NaN, ...
    'maxRiseTrue', NaN, 'marginEst', NaN, 'marginTrue', NaN, 'rmsPos', NaN, 'rmsWaiter', NaN, ...
    't', [], 'dAng', []);
use = logical(est.active(:)) & logical(est.valid(:)) & est.t(:) >= gt.t(1) + opts.skip & est.t(:) <= gt.t(end);
if ~any(use), return, end
t = est.t(use);
at = @(f) interp1(gt.t(:), double(gt.(f)), t(:));
r.t = t(:);
r.dAng = est.slosh_ang(use, :) - at('slosh_ang');
dRise = est.wall_rise_est(use) - at('wall_rise_est');
rms = @(e) sqrt(mean(sum(e.^2, 2)));
r.rmsAng = rms(r.dAng);
r.maxAng = max(vecnorm(r.dAng, 2, 2));
r.rmsRate = rms(est.slosh_rate(use, :) - at('slosh_rate'));
r.rmsRise = rms(dRise);
r.maxRise = max(abs(dRise));
r.maxRiseTrue = max(at('wall_rise_est'));
r.marginEst = min(est.spill_margin_est(use));
r.marginTrue = min(at('spill_margin_est'));
r.rmsPos = rms(est.p_cup(use, :) - at('p_cup'));
r.rmsWaiter = rms(est.waiter_err(use) - at('waiter_err'));
end