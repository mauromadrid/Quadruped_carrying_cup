classdef tBallOutcome < matlab.unittest.TestCase
    % Unit tests for metrics.ballOutcome (FUN-01, FUN-06) on a ball bounced
    % by plantBall on a still blade.

    methods (TestClassSetup)
        function enums(~)
            stubData('GroundTruthBus');   % defines BallEvent from the dictionary
        end
    end

    methods (Static)
        function run = bounceRun(T, e, lose)
            % Ball dropped on a still blade at z 0.9 for T s; restitution e.
            % lose: blade removed after 1 s (the ball falls to the floor).
            B = struct('r', 0.02, 'm', 0.0027, 'kd', 0.13, 'e', e, 'e_t', 0.9);
            dt = 0.002; n = round(T / dt);
            x = [0; 0; 1.3; 0; 0; 0; 1]; evl = 1;
            run.gt.t = (0:n - 1)' * dt;
            run.gt.p_ball = zeros(n, 3); run.gt.v_ball = zeros(n, 3);
            run.gt.ball_event = repmat(BallEvent.NONE, n, 1);
            run.gt.state.p_feet = zeros(n, 3, 4);
            for k = 1:n
                rad = 0.075;
                if lose && run.gt.t(k) > 1, rad = 0; end
                pad = struct('c', [0; 0; 0.9], 'n', [0; 0; 1], 'v', zeros(3, 1), 'w', zeros(3, 1), 'radius', rad);
                [x, ev] = plantBall(x, dt, pad, B, 0);
                if ev == 1, evl = 3; elseif ev == 2, evl = 5; end
                run.gt.p_ball(k, :) = x(1:3)'; run.gt.v_ball(k, :) = x(4:6)';
                run.gt.ball_event(k) = BallEvent(evl);
            end
        end
    end

    methods (Test)
        function countsBouncesOnStillBlade(tc)
            % e = 1: only drag loses energy; about 0.5 s per bounce
            run = tc.bounceRun(3, 1.0, false);
            r = metrics.ballOutcome(run, 'CheckFall', false);
            tc.verifyFalse(r.lost);
            tc.verifyGreaterThanOrEqual(r.hits, 4);
            tc.verifyLessThanOrEqual(r.hits, 6);
            tc.verifyEqual(r.apex, 0.30, 'AbsTol', 0.04);   % 0.38 m drop, less with drag
        end

        function lostBallStopsTheCount(tc)
            run = tc.bounceRun(3, 1.0, true);
            r = metrics.ballOutcome(run, 'CheckFall', false);
            tc.verifyTrue(r.lost);
            tc.verifyGreaterThan(r.tLost, 1);
            tc.verifyLessThan(r.tLast, 1);
            tc.verifyFalse(r.pass.fun01);
        end

        function noBallNoHits(tc)
            run = tc.bounceRun(0.5, 1.0, false);
            run.gt.ball_event(:) = BallEvent.NONE;
            r = metrics.ballOutcome(run, 'CheckFall', false);
            tc.verifyEqual(r.hits, 0);
            tc.verifyTrue(isnan(r.tFirst));
        end

        function footSlipIsFun06(tc)
            run = tc.bounceRun(2, 1.0, false);
            run.gt.state.p_feet(end, 1, 2) = 0.03;
            r = metrics.ballOutcome(run, 'CheckFall', false);
            tc.verifyEqual(r.slip, 0.03, 'AbsTol', 1e-12);
            tc.verifyFalse(r.pass.fun06);
        end
    end
end
