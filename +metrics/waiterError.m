function r = waiterError(run, params)
%WAITERERROR CUP-05 waiter error: angle between the cup axis and the specific force.
%   r = metrics.waiterError(run, params) reads run.gt.cup.q_cup and
%   run.gt.cup.f_spec_cup over the samples where the cup is held.
%
%   Convention: f_spec_cup is the specific force in accelerometer form,
%   f = a - g_vec with g_vec = [0 0 -9.81], so it is [0 0 +9.81] at rest and
%   a perfect waiter keeps the cup z axis along f.
%
%   r.rms, r.max   error in rad (NaN if the cup is never held)
%   r.err, r.t     error time series over the held samples
%   r.pass.must / r.pass.should   CUP-05 levels (RMS <= 5 / 2 deg and max <= 15 / 8 deg)
arguments
    run (1,1) struct
    params (1,1) struct = defaultParams()
end
cup = run.gt.cup;
active = logical(cup.active(:));
r = struct('rms', NaN, 'max', NaN, 'err', [], 't', [], ...
    'pass', struct('must', false, 'should', false));
if ~any(active)
    return
end
R = quatToRotm(cup.q_cup(active, :));
zAxis = squeeze(R(:, 3, :)).';          % N x 3, cup z axis in W
if size(zAxis, 2) ~= 3, zAxis = zAxis.'; end
f = cup.f_spec_cup(active, :);
c = cross(zAxis, f, 2);
err = atan2(vecnorm(c, 2, 2), dot(zAxis, f, 2));

r.err = err;
r.t = run.gt.t(active);
r.rms = sqrt(mean(err.^2));
r.max = max(err);
L = params.levels;
r.pass.must = r.rms <= L.waiter_rms.must && r.max <= L.waiter_max.must;
r.pass.should = r.rms <= L.waiter_rms.should && r.max <= L.waiter_max.should;
end
