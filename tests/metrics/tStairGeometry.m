classdef tStairGeometry < matlab.unittest.TestCase
    % Unit tests for metrics.stairGeometry (SCN-05) on hand-made stair models.

    properties
        env
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.env = envGeometry('S17', 6);
        end
    end

    methods
        function st = trueModel(tc, nFound)
            % Stair model equal to the true S17 geometry, first nFound risers.
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            st = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
            e = tc.env; top = e.top(2:7); xr = e.x0(2:7);
            st.detected = true;
            st.n_steps = int32(nFound);
            st.direction = [1; 0];
            for k = 1:nFound
                st.riser_h(k) = top(k) - [0; top(1:5)]' * ((1:6)' == k);
                if k < nFound, st.tread_d(k) = xr(k + 1) - xr(k); end
                st.nosing(:, 1, k) = [xr(k); -0.5; top(k)];
                st.nosing(:, 2, k) = [xr(k); 0.5; top(k)];
            end
        end
    end

    methods (Test)
        function exactModelHasNoError(tc)
            r = metrics.stairGeometry(tc.trueModel(3), tc.env);
            tc.verifyEqual(r.n, 3);
            tc.verifyEqual([r.maxRiser r.maxTread r.maxNosing], [0 0 0], 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.should);
            tc.verifyTrue(r.pass.must);
        end

        function errorsAreMeasuredPerRiser(tc)
            st = tc.trueModel(3);
            st.riser_h(2) = st.riser_h(2) + 0.015;          % between Should and Must
            st.tread_d(1) = st.tread_d(1) - 0.012;
            st.nosing(1, 2, 3) = st.nosing(1, 2, 3) + 0.009;    % along the stair
            st.nosing(3, 2, 3) = st.nosing(3, 2, 3) + 0.012;    % height: hypot = 15 mm
            r = metrics.stairGeometry(st, tc.env);
            tc.verifyEqual(r.riserErr, [0; 0.015; 0], 'AbsTol', 1e-12);
            tc.verifyEqual(r.treadErr, [0.012; 0], 'AbsTol', 1e-12);
            tc.verifyEqual(r.nosingErr(3), 0.015, 'AbsTol', 1e-12);
            tc.verifyTrue(r.pass.must);
            tc.verifyFalse(r.pass.should);
        end

        function mustFailsOnLargeNosingError(tc)
            st = tc.trueModel(2);
            st.nosing(1, :, 1) = st.nosing(1, :, 1) + 0.04;
            r = metrics.stairGeometry(st, tc.env);
            tc.verifyFalse(r.pass.must);
            tc.verifyEqual(r.maxNosing, 0.04, 'AbsTol', 1e-12);
        end

        function noStairsFails(tc)
            st = tc.trueModel(0);
            st.detected = false;
            r = metrics.stairGeometry(st, tc.env);
            tc.verifyEqual(r.n, 0);
            tc.verifyFalse(r.pass.must);
            tc.verifyTrue(isnan(r.maxNosing));
        end

        function perturbedStairsUseTheirOwnGeometry(tc)
            dh = [0.01; -0.01; zeros(8, 1)]; dd = [0.02; zeros(9, 1)];
            env = envGeometry('S17', 6, dh, dd);
            st = tc.trueModel(2);
            st.riser_h(1:2) = [0.18; 0.16];
            st.tread_d(1) = 0.30;
            st.nosing(1, :, 2) = 1.30;
            st.nosing(3, :, 1) = 0.18; st.nosing(3, :, 2) = 0.34;
            r = metrics.stairGeometry(st, env);
            tc.verifyEqual([r.maxRiser r.maxTread r.maxNosing], [0 0 0], 'AbsTol', 1e-12);
        end
    end
end
