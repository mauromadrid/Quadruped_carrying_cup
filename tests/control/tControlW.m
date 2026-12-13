classdef tControlW < matlab.unittest.TestCase
    % Unit tests of controller W's solvers: SRBD MPC (srbdMpc) and the
    % whole-body force QP (forceQp).

    properties
        P
        rF
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = controlWParams();
            % feet of the B2 standing pose relative to the CoM
            tc.rF = [0.33 0.33 -0.33 -0.33; -0.15 0.15 -0.15 0.15; -0.546 -0.546 -0.546 -0.546];
        end
    end

    methods
        function [f, info, fH] = solveMpc(tc, contact, x0Off)
            M = tc.P.mpc;
            n = M.n;
            xr = repmat([0; 0; 0; 0; 0; 0.546; zeros(6, 1)], 1, n);
            x0 = xr(:, 1) + x0Off;
            rF = repmat(tc.rF, 1, 1, n);
            [f, fH, info] = srbdMpc(x0, xr, contact, rF, false(M.n_ia, 1), M);
        end
    end

    methods (Test)
        function standingCarriesTheWeight(tc)
            M = tc.P.mpc;
            [f, info] = tc.solveMpc(true(4, M.n), zeros(12, 1));
            tc.verifyGreaterThan(info.status, 0);
            tc.verifyEqual(sum(f(3, :)), M.m * M.g, 'RelTol', 0.03);
            tc.verifyEqual(f(3, :), repmat(M.m * M.g / 4, 1, 4), 'RelTol', 0.15);
            tc.verifyLessThan(max(abs(f(1:2, :)), [], 'all'), 5);
        end

        function swingFeetCarryNothing(tc)
            M = tc.P.mpc;
            c = true(4, M.n);
            c([1 4], :) = false;                 % trot pair FR + RL in swing
            [f, info, fH] = tc.solveMpc(c, zeros(12, 1));
            tc.verifyGreaterThan(info.status, 0);
            tc.verifyEqual(f(:, [1 4]), zeros(3, 2));
            tc.verifyEqual(squeeze(fH(:, [1 4], :)), zeros(3, 2, size(fH, 3)));
            % on one diagonal the plan trades a little height for attitude
            tc.verifyEqual(sum(f(3, :)), M.m * M.g, 'RelTol', 0.10);
        end

        function forcesStayInTheFrictionCone(tc)
            M = tc.P.mpc;
            off = zeros(12, 1); off(10) = 0.5;  % body moving 0.5 m/s sideways in x: brake
            [f, info] = tc.solveMpc(true(4, M.n), off);
            tc.verifyGreaterThan(info.status, 0);
            tc.verifyLessThan(sum(f(1, :)), -10);   % pushes back against the motion
            tc.verifyLessThanOrEqual(abs(f(1, :)), M.mu * f(3, :) + 1e-6);
            tc.verifyLessThanOrEqual(abs(f(2, :)), M.mu * f(3, :) + 1e-6);
            tc.verifyLessThanOrEqual(f(3, :), M.fz_max + 1e-6);
        end

        function qpTracksWrenchWithinTorques(tc)
            Q = tc.P.qp;
            m = tc.P.mpc.m; g = tc.P.mpc.g;
            wDes = [20; 0; m * g; 0; 5; 0];
            fM = repmat([0; 0; m * g / 4], 1, 4);
            JtR = repmat(0.3 * eye(3), 1, 1, 4);
            [f, info] = forceQp(wDes, fM, tc.rF, true(4, 1), JtR, false(48, 1), Q);
            tc.verifyGreaterThan(info.status, 0);
            tc.verifyEqual(sum(f, 2), wDes(1:3), 'AbsTol', 2);
            for i = 1:4
                tc.verifyLessThanOrEqual(abs(JtR(:, :, i) * f(:, i)), Q.tau_margin * Q.tau_max(:) + 1e-6);
                tc.verifyLessThanOrEqual(norm(f(1:2, i)), sqrt(2) * Q.mu * f(3, i) + 1e-6);
            end
        end

        function qpSwingLegIsZero(tc)
            Q = tc.P.qp;
            m = tc.P.mpc.m; g = tc.P.mpc.g;
            st = [false; true; true; false];
            fM = [zeros(3, 1), [0; 0; m * g / 2], [0; 0; m * g / 2], zeros(3, 1)];
            [f, info] = forceQp([0; 0; m * g; 0; 0; 0], fM, tc.rF, st, repmat(0.3 * eye(3), 1, 1, 4), false(48, 1), Q);
            tc.verifyGreaterThan(info.status, 0);
            tc.verifyEqual(f(:, [1 4]), zeros(3, 2), 'AbsTol', 1e-9);
        end
    end
end
