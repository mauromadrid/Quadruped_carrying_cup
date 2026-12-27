classdef tScanMetrics < matlab.unittest.TestCase
    % Unit tests for metrics.scanCoverage (SCN-01/02) and metrics.mapAccuracy
    % (SCN-04) on hand-made elevation maps.

    properties
        flat
        s17
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.flat = envGeometry('FLAT', 6);
            tc.s17 = envGeometry('S17', 6);
        end
    end

    methods
        function m = emptyMap(~, centre)
            n = 200; res = 0.05;
            m.res = res;
            m.origin = centre(:) - (n / 2 - 0.5) * res;
            m.observed = false(n);
            m.height = zeros(n, 'single');
        end

        function [x, y] = cells(~, m)
            n = size(m.observed, 1);
            [ix, iy] = ndgrid(1:n, 1:n);
            x = m.origin(1) + (ix - 1) * m.res;
            y = m.origin(2) + (iy - 1) * m.res;
        end

        function m = trueMap(tc, env)
            m = tc.emptyMap([0 0]);
            [x, y] = tc.cells(m);
            z = zeros(size(x));
            for b = 1:numel(env.top)
                in = x >= env.x0(b) & x <= env.x1(b) & y >= env.y0(b) & y <= env.y1(b);
                z(in) = max(z(in), env.top(b));
            end
            m.height = single(z);
            m.observed = true(size(x));
        end
    end

    methods (Test)
        function fullMapGivesFullCoverage(tc)
            m = tc.emptyMap([0 0]);
            m.observed(:) = true;
            r = metrics.scanCoverage(m, [0 0 0.55], tc.flat);
            tc.verifyEqual([r.ring r.near], [1 1]);
            tc.verifyTrue(r.pass.scn01 && r.pass.scn02 && r.should.scn01 && r.should.scn02);
        end

        function emptyMapGivesZero(tc)
            r = metrics.scanCoverage(tc.emptyMap([0 0]), [0 0 0.55], tc.flat);
            tc.verifyEqual([r.ring r.near], [0 0]);
            tc.verifyFalse(r.pass.scn01 || r.pass.scn02);
        end

        function frontHalfGivesHalf(tc)
            m = tc.emptyMap([0 0]);
            [x, ~] = tc.cells(m);
            m.observed = x > 0;
            r = metrics.scanCoverage(m, [0 0 0.55], tc.flat);
            tc.verifyEqual(r.ring, 0.5, 'AbsTol', 0.02);
        end

        function ringFollowsTheRobot(tc)
            m = tc.emptyMap([1 0]);                     % map centred elsewhere
            [x, y] = tc.cells(m);
            m.observed = hypot(x - 1, y) <= 5.2;
            r = metrics.scanCoverage(m, [1 0 0.55], tc.flat);
            tc.verifyEqual(r.ring, 1);
        end

        function cellsHiddenByStairsAreLeftOut(tc)
            m = tc.emptyMap([0 0]);
            m.observed(:) = true;
            rF = metrics.scanCoverage(m, [0 0 0.55], tc.flat);
            rS = metrics.scanCoverage(m, [0 0 0.55], tc.s17);
            tc.verifyLessThan(rS.nRing, rF.nRing);      % treads behind higher risers are hidden
            tc.verifyEqual(rS.ring, 1);
        end

        function robotFootprintSetsTheNearRing(tc)
            m = tc.emptyMap([0 0]);
            [x, y] = tc.cells(m);
            m.observed = abs(x) > 0.53 | abs(y) > 0.34; % everything beyond footprint + 0.1 m in x and y
            r = metrics.scanCoverage(m, [0 0 0.55], tc.flat);
            tc.verifyGreaterThan(r.near, 0.9);
            tc.verifyLessThan(r.near, 1);               % the corners inside the rounded ring stay missed
        end

        function exactMapHasZeroError(tc)
            r = metrics.mapAccuracy(tc.trueMap(tc.s17), [0 0 0.55], tc.s17);
            tc.verifyGreaterThan(r.n, 100);
            tc.verifyEqual(r.rmse, 0, 'AbsTol', 1e-6);
            tc.verifyTrue(r.pass.must && r.should);
        end

        function offsetGivesItsRmse(tc)
            m = tc.trueMap(tc.s17);
            m.height = m.height + 0.02;
            r = metrics.mapAccuracy(m, [0 0 0.55], tc.s17);
            tc.verifyEqual(r.rmse, 0.02, 'AbsTol', 1e-6);
            tc.verifyEqual(r.bias, 0.02, 'AbsTol', 1e-6);
            tc.verifyTrue(r.pass.must);
            tc.verifyFalse(r.should);
        end

        function onlyTreadsWithinRangeCount(tc)
            m = tc.trueMap(tc.s17);
            [x, y] = tc.cells(m);
            far = hypot(x, y) > 3.05;
            m.height(far) = 9;                          % garbage beyond 3 m
            m.height(m.height < 0.01) = -1;             % garbage on the floor
            r = metrics.mapAccuracy(m, [0 0 0.55], tc.s17);
            tc.verifyEqual(r.rmse, 0, 'AbsTol', 1e-6);
        end

        function riserEdgeCellsAreLeftOut(tc)
            m = tc.trueMap(tc.s17);
            [x, ~] = tc.cells(m);
            edge = false(size(x));
            for b = 2:numel(tc.s17.top)
                if isfinite(tc.s17.top(b)), edge = edge | abs(x - tc.s17.x0(b)) < 0.04; end
            end
            m.height(edge) = m.height(edge) + 0.3;
            r = metrics.mapAccuracy(m, [0 0 0.55], tc.s17);
            tc.verifyEqual(r.rmse, 0, 'AbsTol', 1e-6);
        end

        function unobservedCellsDoNotCount(tc)
            m = tc.trueMap(tc.s17);
            m.observed(:) = false;
            r = metrics.mapAccuracy(m, [0 0 0.55], tc.s17);
            tc.verifyEqual(r.n, 0);
            tc.verifyTrue(isnan(r.rmse));
            tc.verifyFalse(r.pass.must);
        end
    end
end