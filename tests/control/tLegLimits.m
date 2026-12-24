classdef tLegLimits < matlab.unittest.TestCase
    % Explicit joint limits of a leg without ground contact (legLimit, legDyn).

    methods (Test)
        function massMatrixMatchesTheRobotModel(tc)
            rb = b2z1Tree('floating');
            [~, idx] = b2z1JointMap(rb);
            for q = [0.3 -0.2; 1.1 0.4; -1.6 -2.2]
                qr = homeConfiguration(rb);
                qr(1:7) = [1 0 0 0 0 0 0]';
                qr(idx(1:12)) = repmat(q, 4, 1);
                Mf = massMatrix(rb, qr);
                G = gravityTorque(rb, qr);
                for leg = 1:4
                    v = idx(3*leg-2:3*leg) - 1;      % velocity index: the quaternion has one more entry
                    [M, Gm] = legDyn(q, leg);
                    tc.verifyEqual(M - 0.1 * eye(3), Mf(v, v), 'AbsTol', 3e-3);
                    tc.verifyEqual(Gm * [0; 0; 9.81], reshape(G(v), 3, 1), 'AbsTol', 0.2);
                end
            end
        end

        function smallTorquesPassUnchanged(tc)
            L = limits();
            tau = [5; -10; 8];
            tc.verifyEqual(legLimit(tau, [0; 0.8; -1.5], [1; 2; -3], [0; 0; 9.81], 1, L), tau);
        end

        function speedStaysBelowTheLimit(tc)
            % full motor torque on every joint for 0.1 s, command every 2 ms
            L = limits();
            for sgn = [1 -1]
                [~, qd] = drive(L, sgn * [200; 200; 320], [0; 1; -1.6]);
                tc.verifyLessThan(max(abs(qd), [], 2), 1.03 * L.v);
            end
            Lf = L; Lf.k_v = 1e6; Lf.k_q = 1e4;         % without the limits the case does exceed them
            [~, qd] = drive(Lf, [200; 200; 320], [0; 1; -1.6]);
            tc.verifyGreaterThan(max(abs(qd(3, :))), 1.3 * L.v(3));
        end

        function jointStopsBeforeItsAngleLimit(tc)
            L = limits();
            [q, ~] = drive(L, [0; 0; 320], [0; 1; -1.6]);
            tc.verifyLessThan(max(q(3, :)), -0.43);
            tc.verifyGreaterThan(max(q(3, :)), -0.65);  % and uses the range it has
            q = drive(L, [0; 0; -320], [0; 1; -1.6]);
            tc.verifyGreaterThan(min(q(3, :)), -2.82);
        end
    end
end

function [Q, V] = drive(L, tau0, q)
% Leg on a fixed level base, constant wanted torque.
h = 1e-4; qd = zeros(3, 1); n = 1500; Q = zeros(3, n); V = Q; tau = zeros(3, 1);
for k = 1:n
    if mod(k - 1, 20) == 0, tau = legLimit(tau0, q, qd, [0; 0; 9.81], 1, L); end
    [M, Gm] = legDyn(q, 1);
    qd = qd + h * (M \ (tau - qd - Gm * [0; 0; 9.81]));
    q = q + h * qd;
    Q(:, k) = q; V(:, k) = qd;
end
end

function L = limits()
persistent P
if isempty(P), P = controlWParams(); end
L = P.lim;
end
