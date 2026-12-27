function J = legJac(q, leg)
%LEGJAC Foot position Jacobian d(legFK)/dq (base frame, 3 x 3).
%#codegen
[~, sy, l1, l2, l3] = legGeom(leg);
s3 = l3 * sin(q(2) + q(3)); c3 = l3 * cos(q(2) + q(3));
x = -l2 * sin(q(2)) - s3;               % leg plane, as in legFK
z = -l2 * cos(q(2)) - c3;
c = cos(q(1)); s = sin(q(1));
J = [0,                      z,      -c3
     -s * sy * l1 - c * z,   s * x,  -s * s3
     c * sy * l1 - s * z,    -c * x, c * s3];
end
