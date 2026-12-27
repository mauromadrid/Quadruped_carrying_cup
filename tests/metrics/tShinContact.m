classdef tShinContact < matlab.unittest.TestCase
    % Unit tests for metrics.shinContact with a horizontal shin and one stair brick.

    methods (Static)
        function [run, low, tip] = posedRun()
            % All legs: thigh straight down, shin horizontal, pointing forward (+x).
            % low: height of its lowest point (first box, at the knee), tip: x of its front end
            % on the front legs (last box), both worked out by hand from the box sizes.
            run = makeTestRun(51, 0.01);
            q = repmat([0 0 -pi/2], 1, 4);
            run.gt.state.q = repmat([q zeros(1, 6)], 51, 1);
            run.gt.state.p_WB = repmat([0 0 1], 51, 1);
            P = legPoints([0; 0; -pi/2], 1);
            low = 1 + P(3, 3) - 0.002 - (0.05 * cos(1.2) + 0.009 * sin(1.2));
            tip = P(1, 3) + 0.31 + 0.025 * sin(2) - 0.0175 * cos(2);
        end

        function env = brick(x0, x1, top)
            % Floor (never looked at) and one stair brick from x0 to x1.
            env.n_steps = 1;
            env.size = [10 10 0.1; x1 - x0, 2, top];
            env.pos = [0 0 -0.05; (x0 + x1) / 2, 0, top / 2];
        end
    end

    methods (Test)
        function boxesMatchTheRobotModel(tc)
            doc = xmlread(fullfile(projectRoot(), 'robot', 'b2z1.urdf'));
            links = doc.getElementsByTagName('link'); B = metrics.shinBoxes(); seen = 0;
            for i = 0:links.getLength() - 1
                if ~endsWith(char(links.item(i).getAttribute('name')), '_calf'), continue, end
                col = links.item(i).getElementsByTagName('collision'); n = 0;
                for j = 0:col.getLength() - 1
                    bx = col.item(j).getElementsByTagName('box');
                    if bx.getLength() == 0, continue, end
                    n = n + 1; o = col.item(j).getElementsByTagName('origin').item(0);
                    xyz = sscanf(char(o.getAttribute('xyz')), '%f')'; rpy = sscanf(char(o.getAttribute('rpy')), '%f')';
                    tc.verifyEqual([xyz(1) xyz(3) rpy(2) sscanf(char(bx.item(0).getAttribute('size')), '%f')'], B(n, :), 'AbsTol', 1e-9);
                    tc.verifyEqual([xyz(2) rpy(1) rpy(3)], [0 0 0], 'AbsTol', 1e-9);
                end
                tc.verifyEqual(n, size(B, 1)); seen = seen + 1;
            end
            tc.verifyEqual(seen, 4);
        end
        function noContactAboveTheStairs(tc)
            [run, low] = tc.posedRun();
            r = metrics.shinContact(run, tc.brick(-2, 2, low - 0.01));
            tc.verifyEqual(r.depth, zeros(1, 4));
            tc.verifyEqual(r.share, zeros(1, 4));
            tc.verifyTrue(isnan(r.time));
            tc.verifyTrue(r.pass);
        end

        function depthBelowTheTread(tc)
            [run, low] = tc.posedRun();
            r = metrics.shinContact(run, tc.brick(-2, 2, low + 0.04));
            tc.verifyEqual(r.depth, 0.04 * ones(1, 4), 'AbsTol', 1e-9);
            tc.verifyEqual(r.share, ones(1, 4));
            tc.verifyFalse(r.pass);
        end

        function depthBehindTheRiser(tc)
            % Front feet 6 cm behind the riser face, rear legs in front of it.
            [run, ~, tip] = tc.posedRun();
            r = metrics.shinContact(run, tc.brick(tip - 0.06, 3, 0.95));
            tc.verifyEqual(r.depth, [0.06 0.06 0 0], 'AbsTol', 1e-9);
        end

        function turnedRobotIsChecked(tc)
            % Facing -x the rear shins are the ones at large x.
            [run, ~, tip] = tc.posedRun();
            run.gt.state.q_WB = repmat([0 0 0 1], 51, 1);
            kneeRear = legPoints([0; 0; -pi/2], 3);
            past = 0.05 * sin(1.2) + 0.009 * cos(1.2) - 0.03;      % the first box reaches past the knee
            x0 = -kneeRear(1, 3) + past - 0.05;
            r = metrics.shinContact(run, tc.brick(x0, 3, 0.95));
            tc.verifyEqual(r.depth, [0 0 0.05 0.05], 'AbsTol', 1e-9);
            tc.verifyLessThan(-tip, x0);
        end

        function timeAndShare(tc)
            % In the stairs only during the second half of the run.
            [run, low] = tc.posedRun();
            run.gt.state.p_WB(1:25, 3) = 2;
            r = metrics.shinContact(run, tc.brick(-2, 2, low + 0.04), 'Dt', 0.01);
            tc.verifyEqual(r.share, 26 / 51 * ones(1, 4), 'AbsTol', 1e-9);
            tc.verifyEqual(r.time, 0.25, 'AbsTol', 1e-9);
        end
    end
end
