classdef tRoughGround < matlab.unittest.TestCase
    %TROUGHGROUND The ROUGH environment: low boards across the path, no stairs.

    methods (Test)
        function boardsLieOnTheFloor(tc)
            p = defaultParams();
            G = envGeometry('ROUGH', 6);
            tc.verifyEqual(G.n_steps, 0);
            tc.verifyEqual(G.top(2:7), p.env.board_h(:), 'AbsTol', 1e-12);
            tc.verifyEqual(G.pos(2:7, 3) - G.size(2:7, 3) / 2, zeros(6, 1), 'AbsTol', 1e-12);
            tc.verifyGreaterThan(G.x0(3:7), G.x1(2:6));                       % one after the other
            left = p.env.board_side == 1; right = p.env.board_side == -1;
            b = 2:7;
            tc.verifyGreaterThanOrEqual(G.y0(b(left)), -1e-12);
            tc.verifyLessThanOrEqual(G.y1(b(right)), 1e-12);
        end

        function seedsChangeTheHeights(tc)
            dh = [0.01; -0.01; zeros(8, 1)];
            G = envGeometry('ROUGH', 6, dh); H = envGeometry('ROUGH', 6);
            tc.verifyEqual(G.top(2:3) - H.top(2:3), dh(1:2), 'AbsTol', 1e-12);
        end

        function stairsAreUnchanged(tc)
            G = envGeometry('S17', 6);
            tc.verifyEqual(G.top(2:7), 0.17 * (1:6)', 'AbsTol', 1e-12);
            tc.verifyEqual(G.x0(2), 1.0, 'AbsTol', 1e-12);
            F = envGeometry('FLAT', 6);
            tc.verifyTrue(all(isinf(F.top(2:7))));
        end
    end
end
