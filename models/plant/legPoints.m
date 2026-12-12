function P = legPoints(q, leg)
%LEGPOINTS Hip, thigh joint, knee and foot centre of leg 1..4 in the base frame (3 x 4).
%#codegen
[hip, sy, l1, l2, l3] = legGeom(leg);
c = cos(q(1)); s = sin(q(1));
Rx = [1 0 0; 0 c -s; 0 s c];
c2 = cos(q(2)); s2 = sin(q(2));
c23 = cos(q(2) + q(3)); s23 = sin(q(2) + q(3));
th = hip + Rx * [0; sy * l1; 0];
kn = th + Rx * [-l2 * s2; 0; -l2 * c2];
ft = kn + Rx * [-l3 * s23; 0; -l3 * c23];
P = [hip th kn ft];
end