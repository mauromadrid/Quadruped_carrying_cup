function r = waiterError(run, params)
%WAITERERROR CUP-05 waiter error: angle between the cup axis and the specific force.
%   r = metrics.waiterError(run, params) reads run.gt.cup.q_cup and
%   run.gt.cup.f_spec_cup over the samples where the cup is held.
%
%   Convention: f_spec_cup is the specific force in accelerometer form,
%   f = a - g_vec with g_vec = [0 0 -9.81], so it is [0 0 +9.81] at rest and
%   a perfect waiter keeps the cup z axis along f.
%
%   The specific force is low-passed first (second-order Butterworth, cutoff
%   params.levels.waiter_fc = 15 Hz, forward only): millisecond spikes at foot
%   impacts do not move the water (Mauro, 2026-12-18). The filter starts settled
%   at the first real force sample (the force is logged as 0 at the start of a run).
%
%   r.rms, r.max   error in rad (NaN if the cup is never held)
%   r.err, r.t     error time series over the held samples
%   r.raw_rms, r.raw_max   same without the filter, not judged
%   r.pass.must / r.pass.should   CUP-05 levels (RMS <= 5 / 2 deg and max <= 15 / 8 deg)
arguments
    run (1,1) struct
    params (1,1) struct = defaultParams()
end
cup = run.gt.cup;
active = logical(cup.active(:));
r = struct('rms', NaN, 'max', NaN, 'err', [], 't', [], 'raw_rms', NaN, 'raw_max', NaN, ...
    'pass', struct('must', false, 'should', false));
if ~any(active)
    return
end
R = quatToRotm(cup.q_cup(active, :));
zAxis = squeeze(R(:, 3, :)).';          % N x 3, cup z axis in W
if size(zAxis, 2) ~= 3, zAxis = zAxis.'; end
f = cup.f_spec_cup(active, :);
first = find(vecnorm(f, 2, 2) > 1, 1);
if isempty(first), first = 1; end
f(1:first-1, :) = repmat(f(first, :), first - 1, 1);
t = run.gt.t(active);
err = angleTo(zAxis, lowPass(f, median(diff(t)), params.levels.waiter_fc));
raw = angleTo(zAxis, f);
r.raw_rms = sqrt(mean(raw.^2));
r.raw_max = max(raw);

r.err = err;
r.t = t;
r.rms = sqrt(mean(err.^2));
r.max = max(err);
L = params.levels;
r.pass.must = r.rms <= L.waiter_rms.must && r.max <= L.waiter_max.must;
r.pass.should = r.rms <= L.waiter_rms.should && r.max <= L.waiter_max.should;
end

function a = angleTo(z, f)
a = atan2(vecnorm(cross(z, f, 2), 2, 2), dot(z, f, 2));
end

function y = lowPass(x, dt, fc)
%LOWPASS Second-order Butterworth (bilinear, prewarped), settled at the first sample.
w = tan(pi * fc * dt);
d = 1 + sqrt(2) * w + w^2;
b = w^2 * [1 2 1] / d;
a = [1, 2 * (w^2 - 1) / d, (1 - sqrt(2) * w + w^2) / d];
y = filter(b, a, x - x(1, :)) + x(1, :);
end
