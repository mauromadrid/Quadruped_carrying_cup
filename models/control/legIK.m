function q = legIK(p, leg, q3max)
%LEGIK Joint angles [hip; thigh; calf] that put the foot centre of leg 1..4
%   at p (base frame). Knee bent backwards (calf < 0), as on the B2.
%   Targets out of reach are clamped to the nearest reachable point.
%   q3max: straightest calf angle allowed (rad, default -0.43, its limit).
%#codegen
if nargin < 3, q3max = -0.43; end
[hip, sy, l1, l2, l3] = legGeom(leg);
r = p(:) - hip;
L = max(r(2)^2 + r(3)^2 - l1^2, 1e-6);
z = -sqrt(L);
q1 = atan2(r(3), r(2)) - atan2(z, sy * l1);
q1 = atan2(sin(q1), cos(q1));
% hip abduction kept within +-0.6 rad (limit 0.87): a step-down swing ahead of
% a nose-down body passed near hip height, where q1 swings fast, and the hip
% hit its limit (W descent, S17)
q1 = min(max(q1, -0.6), 0.6);
x = r(1);
D = (x^2 + z^2 - l2^2 - l3^2) / (2 * l2 * l3);
D = min(max(D, -1), cos(q3max));      % the calf limit keeps the knee bent
q3 = -acos(D);
a = l2 + l3 * cos(q3);
b = l3 * sin(q3);
q2 = atan2(-x, -z) - atan2(b, a);
q = [q1; q2; q3];
end