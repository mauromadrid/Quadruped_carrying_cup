function p = legFK(q, leg)
%LEGFK Foot centre in the base frame, q = [hip; thigh; calf] of leg 1..4 (FR FL RR RL).
%#codegen
[hip, sy, l1, l2, l3] = legGeom(leg);
x = -l2 * sin(q(2)) - l3 * sin(q(2) + q(3));
z = -l2 * cos(q(2)) - l3 * cos(q(2) + q(3));
c = cos(q(1)); s = sin(q(1));
p = hip + [x; c * sy * l1 - s * z; s * sy * l1 + c * z];
end