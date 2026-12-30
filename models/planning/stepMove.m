function v = stepMove(v, e, K, dt, j)
%STEPMOVE Speed of the base reference on a side step: e (m) left to go, at most
%   K.step_v(j) fast, speeding up and braking with K.step_a(j). dt: time step;
%   j: 1 to the ball, 2 back to the middle.
%#codegen
d = norm(e);
vc = zeros(size(e));
if d > 1e-6, vc = e / d * min([K.step_v(j), sqrt(2 * 0.8 * K.step_a(j) * d), 0.5 * d / dt]); end
dv = vc - v; n = norm(dv);
if n > K.step_a(j) * dt, dv = dv * (K.step_a(j) * dt / n); end
v = v + dv;
end
