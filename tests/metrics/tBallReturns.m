classdef tBallReturns < matlab.unittest.TestCase
    % metrics.ballReturns on event sequences written by hand.
    methods (Static)
        function run = events(seq, xy)
            % seq: BallEvent codes 0.2 s apart; xy: ball position at each
            G = defaultParams().table; G.frame = [0 0 0]; n = numel(seq);
            run.gt.t = (0:20 * n - 1)' * 0.01;
            run.gt.ball_event = repelem(seq(:), 20);
            q = repelem(xy, 20, 1);
            run.gt.p_ball = [q(:, 1) + G.x0, q(:, 2) + G.y0, ones(20 * n, 1)];
            run.gt.v_ball = zeros(20 * n, 3);
        end
    end
    methods (Test)
        function sortsOutcomes(tc)
            % returned left; net; short; missed; returned right; long; volley
            seq = [1 2 3 2 5, 1 2 3 4 5, 1 2 3 2 5, 1 2 5, 1 2 3 2 5, 1 2 3 5, 1 3 2 5];
            x = [2 .7 -.4 2 3, 2 .7 -.4 1.3 1.2, 2 .7 -.4 .9 2, 2 .7 -1, 2 .7 -.4 1.9 3, 2 .7 -.4 3.2, 2 -.4 2 3];
            y = zeros(size(x)); y(4) = 0.3; y(22) = -0.3;
            r = metrics.ballReturns(tc.events(seq, [x' y']), 'CheckFall', false, 'Table', setfield(defaultParams().table, 'frame', [0 0 0]));
            tc.verifyEqual(r.why, ["returned"; "net"; "short"; "missed"; "returned"; "long"; "volley"]);
            tc.verifyEqual(r.rate, 2 / 7, 'AbsTol', 1e-12);
            tc.verifyEqual(r.zone, [1; 0; 0; 0; 2; 0; 0]);
            tc.verifyFalse(r.pass.fun02);
        end
        function openBallIsNotCounted(tc)
            r = metrics.ballReturns(tc.events([1 2 3 2 5 1 2], [2 .7 -.4 2 3 2 .7; zeros(1, 7)]'), 'CheckFall', false, 'Table', setfield(defaultParams().table, 'frame', [0 0 0]));
            tc.verifyEqual(r.n, 1); tc.verifyTrue(r.pass.fun02);
        end
        function planErrorAtTheHit(tc)
            % planned 100 ms ahead 1 cm beside where the ball is
            run = tc.events([1 2 3 2 5], [2 .7 -.4 2 3; zeros(1, 5)]');
            p0 = defaultParams(); G = p0.table; G.frame = [0 0 0];
            run.gt.p_ball(run.gt.t < 0.4, :) = repmat([G.x0 - 0.4, G.y0, 1], nnz(run.gt.t < 0.4), 1);
            run.ee_ref = struct('t', (0:0.02:1)', 'q', repmat([1 0 0 0], 51, 1), 't_hit', 0.4 * ones(51, 1), ...
                'p', repmat([G.x0 - 0.4, G.y0 + 0.01, 1] - p0.paddle.offset - [0 0 p0.ball.r], 51, 1));
            r = metrics.ballReturns(run, 'CheckFall', false, 'Table', G);
            tc.verifyEqual(r.err100, 0.01, 'AbsTol', 1e-9);
        end
    end
end
