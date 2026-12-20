classdef tStairFit < matlab.unittest.TestCase
    % Staircase detector (stairFit) on made-up elevation maps: six risers of
    % 0.17 m, treads of 0.28 m, first nosing at x = 1 m.

    properties
        P
    end

    methods (TestClassSetup)
        function params(tc)
            tc.P = perceptionParams();
        end
    end

    methods (Test)
        function wholeFlightFromBothEnds(tc)
            for x = [0 3.0]
                st = fit(tc.P, x, []);
                tc.verifyEqual(double(st.n_steps), 6);
                tc.verifyEqual(st.landing_z, [0; 1.02], 'AbsTol', 5e-3);
            end
        end

        function hiddenTreadsDoNotDropTheStepsAtTheRobot(tc)
            % On the top landing with the second tread still hidden, the first
            % riser far below came into view: only that one was kept, and the
            % robot planned its feet 0.85 m too low and fell (S17 down, seed 10).
            st = fit(tc.P, 3.0, [1.28 1.56]);
            tc.verifyEqual(double(st.n_steps), 3);
            tc.verifyEqual(st.landing_z, [0.51; 1.02], 'AbsTol', 5e-3);
            tc.verifyEqual(squeeze(st.nosing(1, 1, 1:3))', 1 + 0.28 * (3:5), 'AbsTol', 0.04);
        end

        function hiddenTreadsSeenFromTheBottom(tc)
            st = fit(tc.P, 0, [1.28 1.56]);
            tc.verifyEqual(double(st.n_steps), 1);
            tc.verifyEqual(st.landing_z, [0; 0.17], 'AbsTol', 5e-3);
        end
    end
end

function st = fit(P, xRobot, hidden)
% Detector output for a robot at xRobot; cells with x in hidden are not observed.
n = P.n; s.origin = [-4; -(n / 2 - 0.5) * P.res];
[ix, iy] = ndgrid(1:n, 1:n);
x = s.origin(1) + (ix - 1) * P.res; y = s.origin(2) + (iy - 1) * P.res;
h = zeros(n);
for k = 0:5, h(x >= 1 + 0.28 * k) = 0.17 * (k + 1); end
obs = x > -1.5 & x < 4.5 & abs(y) < 0.8;
if ~isempty(hidden), obs = obs & ~(x >= hidden(1) & x < hidden(2)); end
s.cnt = 10 * obs; s.sum = s.cnt .* h; s.sum2 = s.cnt .* h .^ 2;
st = stairFit(s, single(h), obs, [xRobot; 0; interp1([-5 1 2.4 5], [0 0 1.02 1.02], xRobot) + 0.55], P);
end