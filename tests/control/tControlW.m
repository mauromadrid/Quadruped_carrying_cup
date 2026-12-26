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

    methods
        function [len, h] = longestLeg(tc, M)
            % body moving on at 0.4 m/s with one rear foot 0.32 m behind its hip: longest leg and
            % lowest body when the force plan is applied
            n = M.n; feet = tc.rF + [0; 0; 0.546]; feet(1, :) = feet(1, :) + 0.06; feet(1, 3) = -0.65;
            hip = zeros(3, 4); for i = 1:4, hip(:, i) = legGeom(i); end
            xr = repmat([0; 0; 0; 0; 0; 0.546; 0; 0; 0; 0.4; 0; 0], 1, n); xr(4, :) = 0.4 * M.dt * (1:n);
            x = xr(:, 1); x(4) = 0; rF = zeros(3, 4, n); for j = 1:n, rF(:, :, j) = feet - xr(4:6, j); end
            [~, F] = srbdMpc(x, xr, true(4, n), rF, false(M.n_ia, 1), M, hip, true(4, n));
            len = 0; h = 1; blk = repelem(1:numel(M.blk), M.blk);
            for k = 1:n
                f = F(:, :, blk(k)); tau = sum(cross(feet - x(4:6), f), 2);
                x = x + M.dt * [x(7:9); x(10:12); M.I_B \ tau; sum(f, 2) / M.m - [0; 0; M.g]];
                R = [1 0 x(2); 0 1 -x(1); -x(2) x(1) 1];
                len = max(len, max(vecnorm(feet - x(4:6) - R * hip))); h = min(h, x(6));
            end
        end

        function rMax = rollAfterPush(tc, M)
            % body 0.10 m beside its reference, on four feet, forces of the MPC every 10 ms
            n = M.n; dt = 0.01; xr = repmat([0; 0; 0; 0; 0; 0.546; zeros(6, 1)], 1, n);
            feet = tc.rF + [0; 0; 0.546]; x = xr(:, 1); x(5) = 0.10; iA = false(M.n_ia, 1);
            rF = repmat(tc.rF, 1, 1, n); rMax = 0;
            for k = 1:60
                [f, ~, ~, iA] = srbdMpc(x, xr, true(4, n), rF, iA, M);
                tau = sum(cross(feet - x(4:6), f), 2);
                x = x + dt * [x(7:9); x(10:12); M.I_B \ tau; sum(f, 2) / M.m - [0; 0; M.g]];
                rMax = max(rMax, abs(x(1)));
            end
        end
    end

    methods (Test)
        function footSolverMatchesTheGeneralOne(tc)
            % random QPs with 4 to 16 feet and many active limits, from a cold start
            rng(3); mu = 0.4; o = mpcActiveSetOptions; settled = 0; N = 13;
            for q = 1:N
                nf = 4 + mod(q, 13); nv = 3 * nf; B = randn(12, nv); H = B' * B + eye(nv);
                g = 60 * randn(nv, 1); g(3:3:end) = g(3:3:end) - 40; cap = 300 + 200 * rand(nf, 1); mt = 50 * rand(nf, 1);
                A = zeros(5 * nf, nv); b = zeros(5 * nf, 1);
                for f = 1:nf
                    A(5 * f - 4:5 * f, 3 * f - 2:3 * f) = [0 0 1; 1 0 -mu; -1 0 -mu; 0 1 -mu; 0 -1 -mu]; b(5 * f - 4:5 * f) = [cap(f); -mt(f) * ones(4, 1)];
                end
                [u, ok] = footForceQp(H, g, cap, mt, mu, false(5, nf), 15); settled = settled + ok;
                if ok
                    [v, st] = mpcActiveSetSolver(H, g, A, b, zeros(0, nv), zeros(0, 1), false(5 * nf, 1), setfield(o, 'UseHessianAsInput', true)); %#ok<SFLD>
                    tc.verifyGreaterThan(st, 0); tc.verifyEqual(u, v, 'AbsTol', 0.01); tc.verifyLessThanOrEqual(max(A * u - b), 1e-4);
                end
            end
            tc.verifyEqual(settled, N);   % on badly conditioned problems it may not, then srbdMpc uses the general solver
        end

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

        function standingLegIsNotOverstretched(tc)
            % body moving away from its standing feet: it goes lower instead of straightening the knees
            M = tc.P.mpc; off = M; off.w_leg = 0;
            [l1, h1] = tc.longestLeg(M); [l0, h0] = tc.longestLeg(off);
            stop = sqrt(0.11973^2 + 0.35^2 * (2 + 2 * cos(0.43)));      % m, hip joint to foot with the knee at its stop
            tc.verifyGreaterThan(l0, stop + 0.01);
            tc.verifyLessThan(l1, stop - 0.002);
            tc.verifyGreaterThan(h1, h0 - 0.02);
        end

        function shortLegsLeaveTheMpcUnchanged(tc)
            M = tc.P.mpc; n = M.n; xr = repmat([0; 0; 0; 0; 0; 0.546; zeros(6, 1)], 1, n);
            x0 = xr(:, 1); x0(11) = 0.2; rF = repmat(tc.rF, 1, 1, n); iA = false(M.n_ia, 1);
            hip = zeros(3, 4); for i = 1:4, hip(:, i) = legGeom(i); end
            [~, a] = srbdMpc(x0, xr, true(4, n), rF, iA, M);
            [~, b, info] = srbdMpc(x0, xr, true(4, n), rF, iA, M, hip, true(4, n));
            tc.verifyEqual(b, a);
            tc.verifyLessThan(info.leg, M.leg_max);
        end

        function mpcGetsTheHipPositions(tc)
            % the leg length limit needs the hips and the standing feet from controlWMpc
            est = stubData('RobotStateBus'); gait = stubData('GaitScheduleBus'); fh = stubData('FootholdPlanBus'); br = stubData('BodyRefBus');
            for i = 1:4, est.p_feet(:, i) = est.p_WB + quatToR(est.q_WB) * legFK(est.q(3*i-2:3*i), i); end
            est.com_W = est.p_WB; gait.stance(:) = true; gait.contact_horizon(:) = true;
            br.x_ref = repmat([0; 0; 0; est.p_WB(:); zeros(6, 1)], 1, size(br.x_ref, 2));
            [~, info] = controlWMpc(est, gait, fh, br, false(tc.P.mpc.n_ia, 1), tc.P);
            len = 0; for i = 1:4, len = max(len, norm(est.p_feet(:, i) - est.p_WB(:) - legGeom(i))); end
            tc.verifyEqual(info.leg, len, 'AbsTol', 0.02);
        end

        function laterForcesKeepTheReserve(tc)
            % reserve for later corrections: none in the first block, full from the fourth on
            M = tc.P.mpc; M.tube_t = 50; M.tube_z = 120; n = M.n;
            xr = repmat([0; 0; 0; 0; 0; 0.546; zeros(6, 1)], 1, n); x0 = xr(:, 1); x0(11) = 1.2;
            [~, fH, info] = srbdMpc(x0, xr, true(4, n), repmat(tc.rF, 1, 1, n), false(M.n_ia, 1), M);
            tc.verifyGreaterThan(info.status, 0);
            for j = 1:numel(M.blk)
                room = M.mu * fH(3, :, j) - max(abs(fH(1:2, :, j)), [], 1);
                tc.verifyGreaterThanOrEqual(room, M.tube_t * M.tube_grow(j) - 1e-4);
                tc.verifyLessThanOrEqual(fH(3, :, j), M.fz_max - M.tube_z * M.tube_grow(j) + 1e-4);
            end
            tc.verifyLessThan(min(M.mu * fH(3, :, 1) - max(abs(fH(1:2, :, 1)), [], 1)), M.tube_t);   % the first one may use all of it
        end

        function bodyBesideItsReferenceStaysLevel(tc)
            % The feet stay where they are when a push moves the body sideways, so the lever
            % arms of the forces change. Without that in the model the MPC rolled the body
            % over while it brought it back. Checked on a simulated rigid body in a trot.
            M = tc.P.mpc;
            roll = zeros(1, 2);
            for c = 1:2
                M.k_arm = c - 1;
                roll(c) = tc.rollAfterPush(M);
            end
            tc.verifyLessThan(roll(2), 0.6 * roll(1));
            tc.verifyLessThan(rad2deg(roll(2)), 6);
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
