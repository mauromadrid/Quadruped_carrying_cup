function [q, qd, err] = armIkStep(q, pD, RD, vD, wD, tcp, nIter, dj)
%ARMIKSTEP Arm joint targets for a TCP pose and twist in base_link.
%   q: previous joint targets (warm start); nIter damped Newton steps toward
%   (pD, RD); qd = J \ [vD; wD] (damped). tcp: TCP point in gripperStator.
%   err = remaining [position (m); orientation (rad)] error norms.
%   dj (6x1, optional): extra damping per joint, for joints near a singularity.
%#codegen
D = 1e-3 * eye(6);
if nargin > 7, D = D + diag(dj); end
for k = 1:nIter
    [p, R, J] = armFk(q, tcp);
    e = [pD - p; 0.5 * (cross(R(:, 1), RD(:, 1)) + cross(R(:, 2), RD(:, 2)) + cross(R(:, 3), RD(:, 3)))];
    q = q + (J' * J + D) \ (J' * e);
end
[p, R, J] = armFk(q, tcp);
e = [pD - p; 0.5 * (cross(R(:, 1), RD(:, 1)) + cross(R(:, 2), RD(:, 2)) + cross(R(:, 3), RD(:, 3)))];
err = [norm(e(1:3)); norm(e(4:6))];
qd = (J' * J + D) \ (J' * [vD; wD]);
end
