classdef tLegKinematics < matlab.unittest.TestCase
    % Analytic B2 leg kinematics (legFK, legIK, legJac) against the URDF tree.

    methods (Test)
        function fkMatchesUrdf(tc)
            rb = b2z1Tree('floating');
            [~, idx] = b2z1JointMap(rb);
            feet = {'FR_foot', 'FL_foot', 'RR_foot', 'RL_foot'};
            rng(1);
            for n = 1:20
                q18 = [repmat([0 0.8 -1.5], 1, 4) zeros(1, 6)]' + [0.3 * randn(12, 1); zeros(6, 1)];
                q18(3:3:12) = min(max(q18(3:3:12), -2.7), -0.5);
                qc = homeConfiguration(rb);
                qc(1:7) = [1 0 0 0 0 0 0]';
                qc(idx) = q18;
                for i = 1:4
                    T = getTransform(rb, qc, feet{i});
                    tc.verifyEqual(legFK(q18(3*i-2:3*i), i), T(1:3, 4), 'AbsTol', 2e-4);
                end
            end
        end

        function ikInvertsFk(tc)
            rng(2);
            for n = 1:50
                i = randi(4);
                q = [0.3 * randn; 0.8 + 0.4 * randn; -1.5 + 0.4 * randn];
                if abs(q(1)) > 0.6, continue, end   % legIK keeps the hip abduction within +-0.6 rad
                tc.verifyEqual(legFK(legIK(legFK(q, i), i), i), legFK(q, i), 'AbsTol', 1e-9);
            end
        end

        function ikKeepsTheCalfOffItsStop(tc)
            % a target out of reach: the calf stops at the given angle, the foot stays on the line to it
            for i = 1:4
                [hip, sy, l1] = legGeom(i);
                p = hip + [-0.2; sy * l1; -0.75];
                q = legIK(p, i, -0.55);
                tc.verifyEqual(q(3), -0.55, 'AbsTol', 1e-9);
                q0 = legIK(p, i);
                tc.verifyEqual(q0(3), -0.43, 'AbsTol', 1e-9);
                d = legFK(q, i) - hip - [0; sy * l1; 0];
                tc.verifyEqual(d(1) / d(3), 0.2 / 0.75, 'AbsTol', 1e-6);
            end
        end

        function jacobianMatchesFiniteDifference(tc)
            q = [0.1; 0.9; -1.6];
            J = legJac(q, 2);
            dq = [1e-4; -2e-4; 3e-4];
            tc.verifyEqual(legFK(q + dq, 2) - legFK(q, 2), J * dq, 'AbsTol', 1e-7);
        end
    end
end