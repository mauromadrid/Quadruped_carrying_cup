function tau = armGravity(q, gB, mPay, comPay)
%ARMGRAVITY Arm joint torques (6x1, N m) that hold the Z1 against gravity.
%   q: arm joints; gB: gravity vector in base_link (R_WB' * [0 0 -9.81]);
%   mPay, comPay: payload mass (kg) and centre (gripperStator frame), e.g.
%   the paddle. Link masses and centres from robot/b2z1.urdf (b2z1Tree); the
%   gripper jaw is taken as closed (fixed on the stator). Base acceleration
%   and arm dynamics are ignored.
%#codegen
off = [0.05 0 0.088 + 0.0585; 0 0 0.045; -0.35 0 0; 0.218 0 0.057; 0.07 0 0; 0.0492 0 0]';
ax = [3 2 2 2 3 1];
m = [0.6733 1.1913 0.8394 0.5640 0.3894 0.2888];
com = [2.47e-06 -0.000252 0.02317; -0.1101 0.0024 0.001583; 0.1061 -0.005418 0.03476; ...
       0.04367 0.003647 -0.001702; 0.03122 0 0.006463; 0.02416 -0.0001735 -0.001439]';
% gripper stator + closed jaw + payload, in the link06 frame
mG = [0.5260, 0.2762, mPay];
cG = [[0.051 + 0.04764; -0.0003582; -0.002492], [0.051 + 0.049 + 0.01321; 0.004767; 0.003805], [0.051; 0; 0] + comPay(:)];
T = eye(3); o = zeros(3, 1);
Z = zeros(3, 6); O = zeros(3, 6); C = zeros(3, 6);
for k = 1:6
    o = o + T * off(:, k);
    T = T * axisRot(ax(k), q(k));
    Z(:, k) = T(:, ax(k));
    O(:, k) = o;
    C(:, k) = o + T * com(:, k);
end
tau = zeros(6, 1);
for k = 1:6
    % gravity force on link k acts on joints 1..k
    F = m(k) * gB(:);
    for j = 1:k
        tau(j) = tau(j) - Z(:, j)' * cross(C(:, k) - O(:, j), F);
    end
end
for g = 1:3
    pg = O(:, 6) + T * cG(:, g);
    F = mG(g) * gB(:);
    for j = 1:6
        tau(j) = tau(j) - Z(:, j)' * cross(pg - O(:, j), F);
    end
end
end

function R = axisRot(a, t)
c = cos(t); s = sin(t);
switch a
    case 1, R = [1 0 0; 0 c -s; 0 s c];
    case 2, R = [c 0 s; 0 1 0; -s 0 c];
    otherwise, R = [c -s 0; s c 0; 0 0 1];
end
end
