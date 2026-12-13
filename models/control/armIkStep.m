function [q, qd, err] = armIkStep(q, pD, RD, vD, wD, tcp, nIter)
%ARMIKSTEP Arm joint targets for a TCP pose and twist in base_link.
%   q: previous joint targets (warm start); nIter damped Newton steps toward
%   (pD, RD); qd = J \ [vD; wD] (damped). tcp: TCP point in gripperStator.
%   err = remaining [position (m); orientation (rad)] error norms.
%#codegen
lam = 1e-3;
for k = 1:nIter
    [p, R, J] = armFk(q, tcp);
    e = [pD - p; 0.5 * (cross(R(:, 1), RD(:, 1)) + cross(R(:, 2), RD(:, 2)) + cross(R(:, 3), RD(:, 3)))];
    q = q + J' * ((J * J' + lam * eye(6)) \ e);
end
[p, R, J] = armFk(q, tcp);
e = [pD - p; 0.5 * (cross(R(:, 1), RD(:, 1)) + cross(R(:, 2), RD(:, 2)) + cross(R(:, 3), RD(:, 3)))];
err = [norm(e(1:3)); norm(e(4:6))];
qd = J' * ((J * J' + lam * eye(6)) \ [vD; wD]);
end
