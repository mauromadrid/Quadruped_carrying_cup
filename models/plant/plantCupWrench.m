function [w, af] = plantCupWrench(lat, cup, af, P)
%PLANTCUPWRENCH Load of the picked-up cup on the hand, once the grasp latched.
%   The cup is not a Simscape body (its mass cannot be switched on during a
%   run), so its weight and inertial force act on the cup frame at the TCP as an
%   external wrench, W: F = m (g - a), torque (R c) x F about the grip point,
%   c = cup centre of mass in the cup frame. a: cup frame acceleration, low-
%   passed (P.cup.w_acc) and one step old (no algebraic loop); the cup's own
%   rotational inertia (5e-4 kg m^2) is left out.
%   cup = [Q_WC(4); p(3); v_W(3); w_W(3); a_W(3)], w = [F(3); tau(3)].
%#codegen
a = cup(14:16);
af = af + min(P.cup.w_acc * P.dt_ctrl, 1) * (a - af);
w = zeros(6, 1);
if ~(P.pick && lat)
    af = a;
    return
end
R = quatToR(cup(1:4));
F = P.pick_mass * ([0; 0; -P.g] - af);
w(1:3) = F;
w(4:6) = cross(R * P.cup.com(:), F);
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end