function [dx, out] = plantSlosh(x, cup, P)
%PLANTSLOSH First-mode slosh of the water in the cup, equivalent pendulum.
%   State x = [psi(2); s(2)]: psi = free-surface tilt relative to the cup
%   about cup x and y (rad), s = psi_dot + Omega (surface rate w.r.t. an
%   inertial frame), so a pure cup rotation leaves the surface level.
%   Surface dynamics (per axis, coupled through |f|):
%       s_dot   = -wn^2 (|f|/g) sin(psi - psi_eq) - 2 zeta wn s
%       psi_dot = s - Omega
%   psi_eq: surface normal along the specific force f = a - g (cup frame).
%   wn from the first cylindrical-tank mode, wn^2 = g k/R tanh(k h/R),
%   k = 1.841 (requirements 1.4, about 3.4 Hz). Wall rise R tan|psi|, so a
%   static tilt of atan(freeboard/R) = 26.6 deg spills.
%   cup = [Q_WC(4); p(3); v_W(3); w_W(3); a_W(3)] of the cup frame.
%   out = [f_C(3); psi_eq(2); wall_rise].
%#codegen
R = quatToR(cup(1:4));
f = R' * (cup(14:16) - [0; 0; -P.g]);          % specific force, cup frame
w = R' * cup(11:13);                         % cup angular rate, cup frame
psiEq = [atan2(-f(2), f(3)); atan2(f(1), f(3))];
fn = norm(f) / P.g;
psi = x(1:2);
s = x(3:4);
Omega = w(1:2);
dx = zeros(4, 1);
if P.cup.held
    dx(1:2) = s - Omega;
    dx(3:4) = -P.cup.wn^2 * fn * sin(psi - psiEq) - 2 * P.cup.zeta * P.cup.wn * s;
end
rise = P.cup.R * tan(min(norm(psi), 1.4));
out = [f; psiEq; rise];
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
