classdef tBallMoving < matlab.unittest.TestCase
    % End of the game: a flying ball counts, one lying at the net does not (ballMoving).
    methods (Test)
        function flyingBallCounts(tc)
            q = zeros(3, 1); n = 0;
            for t = 0:0.02:0.6, [on, q] = ballMoving(q, true, [2.5 - 4 * t; 0; 1], 1); n = n + on; end
            tc.verifyGreaterThanOrEqual(n, 3);
        end
        function lyingBallCountsOnce(tc)
            q = zeros(3, 1); n = 0; rng(1);
            for k = 1:500, [on, q] = ballMoving(q, true, [-3; -0.5; 0.8] + 0.1 * randn(3, 1), 1); n = n + on; end
            tc.verifyEqual(n, 1);
        end
        function lostBallDoesNotCount(tc)
            [on, q] = ballMoving(zeros(3, 1), false, [3; 0; 1], 1);
            tc.verifyFalse(on); tc.verifyEqual(q, zeros(3, 1));
        end
    end
end
