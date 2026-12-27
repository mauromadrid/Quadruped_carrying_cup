classdef tStairGuard < matlab.unittest.TestCase
    % Rejection of impossible stair models (stairGuard): six steps of 0.17 m,
    % treads of 0.28 m, first edge at x = 1 m, robot on the top landing.

    properties
        P
        good
        feet
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.P = planningParams();
            tc.good = flight(4:6, 0.17 * ones(1, 3));
            tc.feet = [3.3 3.3 2.7 2.7; -0.2 0.2 -0.2 0.2; (1.02 + tc.P.r_foot) * ones(1, 4)];
        end
    end

    methods (Test)
        function stateMatchesTheBus(tc)
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            b = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
            g = stairGuardInit();
            tc.verifyEqual(fieldnames(g.held), fieldnames(b));
            tc.verifyEqual(structfun(@class, g.held, 'UniformOutput', false), structfun(@class, b, 'UniformOutput', false));
            tc.verifyEqual(structfun(@size, g.held, 'UniformOutput', false), structfun(@size, b, 'UniformOutput', false));
        end

        function wrongGroundUnderTheFeetIsRejected(tc)
            % S17 down, seed 10: one normal step, but 0.85 m below the feet
            [st, g] = stairGuard(stairGuardInit(), tc.good, tc.feet, true(4, 1), tc.P);
            tc.verifyEqual(st, tc.good);
            [st, g] = stairGuard(g, flight(1, 0.17), tc.feet, true(4, 1), tc.P);
            tc.verifyEqual(st, tc.good);
            tc.verifyEqual(g.rejected, 1);
            [st, g] = stairGuard(g, flight(1:6, 0.17 * ones(1, 6)), tc.feet, true(4, 1), tc.P);
            tc.verifyEqual(double(st.n_steps), 6);               % the next good model is taken
            tc.verifyEqual(g.rejected, 1);
        end

        function footUnloadedForAMomentStillCounts(tc)
            % climb with the cup, EKF seed 8: front feet on step 4, a view of the lower two
            % steps only arrives while both front feet carry almost nothing for 20 ms
            all6 = flight(1:6, 0.17 * ones(1, 6)); low = flight(1:2, [0.17 0.17]);
            f = [1.98 1.98 1.42 1.42; -0.2 0.2 -0.2 0.2; [0.68 0.68 0.34 0.34] + tc.P.r_foot];
            [~, g] = stairGuard(stairGuardInit(), all6, f, true(4, 1), tc.P);
            [st, g] = stairGuard(g, low, f, [false; false; true; true], tc.P);
            tc.verifyEqual(st, all6);
            tc.verifyEqual(g.held, all6, 'the last good model stays the good one');
            st = stairGuard(g, low, f, true(4, 1), tc.P);
            tc.verifyEqual(st, all6);
        end

        function stepOutsideTheMeasuredIntervalIsRejected(tc)
            [~, g] = stairGuard(stairGuardInit(), tc.good, tc.feet, true(4, 1), tc.P);
            st = stairGuard(g, flight(3:6, [0.26 0.17 0.17 0.17]), tc.feet, false(4, 1), tc.P);
            tc.verifyEqual(st, tc.good);
            st = stairGuard(g, flight(3:6, [0.19 0.17 0.17 0.17]), tc.feet, false(4, 1), tc.P);
            tc.verifyEqual(double(st.n_steps), 4);               % uneven stairs are fine
        end

        function feetAtAnEdgeOrInTheAirDoNotCount(tc)
            f = tc.feet; f(1, 1) = 2.38; f(3, 1) = 0.85 + tc.P.r_foot;        % 2 cm before the top edge
            st = flight(4:6, 0.17 * ones(1, 3)); st.nosing(1, :, 3) = 2.36;   % seen 4 cm too early
            [~, g] = stairGuard(stairGuardInit(), st, f, true(4, 1), tc.P);
            tc.verifyEqual(g.rejected, 0);
            f = tc.feet; f(3, 2) = 1.3;
            [~, g] = stairGuard(stairGuardInit(), tc.good, f, [true; false; true; true], tc.P);
            tc.verifyEqual(g.rejected, 0);
        end
    end
end

function st = flight(steps, rise)
% Model of the given steps of the flight, with these step heights below the top.
st = stairGuardInit().held;
n = numel(steps);
st.valid = true; st.detected = true; st.n_steps = int32(n); st.direction = [1; 0];
st.landing_z = [0.17 * (steps(1) - 1); 0];
if steps(end) == 6, st.landing_z(1) = 1.02 - sum(rise); end
st.landing_z(2) = st.landing_z(1) + sum(rise);
z = st.landing_z(1);
for k = 1:n
    z = z + rise(k);
    st.riser_h(k) = rise(k);
    st.nosing(:, 1, k) = [1 + 0.28 * (steps(k) - 1); -0.6; z];
    st.nosing(:, 2, k) = [1 + 0.28 * (steps(k) - 1); 0.6; z];
end
st.tread_d(1:n - 1) = 0.28;
end
