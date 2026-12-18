classdef tStairRun < matlab.unittest.TestCase
    % Unit tests for metrics.stairRun (STR-04, 05, 07, 08, 09, 10) on a
    % hand-made run: the base climbs S17 at constant speed along the slope,
    % feet touch down at chosen spots.

    properties
        env
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.env = envGeometry('S17', 6);
        end
    end

    methods
        function run = makeRun(tc, footX)
            % footX: one touchdown x per foot (1 x 4); the foot is down from
            % t = 1 s on. Base moves from x = 0.5 to 3.0 in 10 s, pitched with the slope.
            slope = atan(0.17 / 0.28);
            t = (0:0.01:10)'; N = numel(t);
            g.t = t;
            g.state.p_WB = [0.5 + 0.25 * t, zeros(N, 1), 0.55 + zeros(N, 1)];
            q = [cos(-slope / 2), 0, sin(-slope / 2), 0];         % nose up
            g.state.q_WB = repmat(q, N, 1);
            P = plantParams();
            g.state.q = repmat(0.5 * ([-0.5 1 -1.5 -0.5 1 -1.5 -0.5 1 -1.5 -0.5 1 -1.5 0.5 1 -1 0 0 0]), N, 1);
            g.state.qd = zeros(N, 18);
            g.tau_applied = repmat(0.5 * P.motor.tau_max(1:18)', N, 1);
            g.state.p_feet = zeros(N, 3, 4);
            g.f_contact = zeros(N, 3, 4);
            for i = 1:4
                g.state.p_feet(:, 1, i) = footX(i);
                g.f_contact(t >= 1, 3, i) = 200;
            end
            g.swing_collision_count = zeros(N, 1, 'int32');
            g.arm_contact = false(N, 1);
            run = struct('gt', g);
        end
    end

    methods (Test)
        function cleanClimbPasses(tc)
            xr = tc.env.x0(2:7)';
            r = metrics.stairRun(tc.makeRun(xr(1:4) + 0.14), tc.env);   % mid-tread
            tc.verifyEqual(r.touchdowns, 4);
            tc.verifyEqual(r.minNosing, 0.14, 'AbsTol', 1e-9);
            tc.verifyEqual(r.minRiser, 0.14, 'AbsTol', 1e-9);
            tc.verifyEqual(r.maxPitchErr, 0, 'AbsTol', 1e-9);
            tc.verifyEqual(r.torqueRatio, 0.5, 'AbsTol', 1e-9);
            tc.verifyEqual(r.limitHits, 0);
            tc.verifyEqual(r.timePerRiser, (xr(6) - xr(1)) / 0.25 / 5, 'AbsTol', 0.02);
            tc.verifyTrue(r.pass.should);
        end

        function descentFacingDown(tc)
            % base going down (x 3.0 -> 0.5), yawed by pi and pitched nose down
            xr = tc.env.x0(2:7)';
            run = tc.makeRun(xr(1:4) + 0.14);
            g = run.gt; t = g.t;
            g.state.p_WB(:, 1) = 3.0 - 0.25 * t;
            slope = atan(0.17 / 0.28);
            qYaw = [0 0 0 1];                                   % yaw pi
            qP = [cos(-slope / 2), 0, sin(-slope / 2), 0];      % nose up about the body y
            % yaw pi then the same body rotation: the nose now points down the flight
            q = [qYaw(1) * qP(1) - qYaw(2:4) * qP(2:4)', qYaw(1) * qP(2:4) + qP(1) * qYaw(2:4) + cross(qYaw(2:4), qP(2:4))];
            g.state.q_WB = repmat(q, numel(t), 1);
            run.gt = g;
            r = metrics.stairRun(run, tc.env);
            % pitch about the body y is unchanged, the flight seen from the base
            % slopes down: the error is twice the slope
            tc.verifyEqual(r.maxPitchErr, 2 * slope, 'AbsTol', 1e-6);
            tc.verifyEqual(r.timePerRiser, (xr(6) - xr(1)) / 0.25 / 5, 'AbsTol', 0.02);
            % nose down facing down the flight: no error
            qP = [cos(slope / 2), 0, sin(slope / 2), 0];
            q = [qYaw(1) * qP(1) - qYaw(2:4) * qP(2:4)', qYaw(1) * qP(2:4) + qP(1) * qYaw(2:4) + cross(qYaw(2:4), qP(2:4))];
            g.state.q_WB = repmat(q, numel(t), 1);
            run.gt = g;
            r = metrics.stairRun(run, tc.env);
            tc.verifyEqual(r.maxPitchErr, 0, 'AbsTol', 1e-6);
        end

        function footNearNosingFails(tc)
            xr = tc.env.x0(2:7)';
            r = metrics.stairRun(tc.makeRun([xr(1) + 0.03, xr(2:4) + 0.14]), tc.env);
            tc.verifyEqual(r.minNosing, 0.03, 'AbsTol', 1e-9);
            tc.verifyFalse(r.pass.must);
        end

        function footAgainstRiserFailsShould(tc)
            xr = tc.env.x0(2:7)';
            r = metrics.stairRun(tc.makeRun([xr(2) - 0.025, xr(2:4) + 0.14]), tc.env);
            tc.verifyEqual(r.minRiser, 0.025, 'AbsTol', 1e-9);
            tc.verifyTrue(r.pass.must);
            tc.verifyFalse(r.pass.should);
        end

        function armContactAndHitsFail(tc)
            xr = tc.env.x0(2:7)';
            run = tc.makeRun(xr(1:4) + 0.14);
            run.gt.arm_contact(500) = true;
            r = metrics.stairRun(run, tc.env);
            tc.verifyTrue(r.armContact);
            tc.verifyFalse(r.pass.must);
            run = tc.makeRun(xr(1:4) + 0.14);
            run.gt.swing_collision_count(end) = 3;
            tc.verifyFalse(metrics.stairRun(run, tc.env).pass.must);
        end

        function jointArrivingAtALimitCounts(tc)
            xr = tc.env.x0(2:7)';
            run = tc.makeRun(xr(1:4) + 0.14);
            run.gt.state.q(300:320, 3) = -0.43;          % FR calf straight (upper limit)
            r = metrics.stairRun(run, tc.env);
            tc.verifyEqual(r.limitHits, 1);
            tc.verifyFalse(r.pass.must);
        end
    end
end
