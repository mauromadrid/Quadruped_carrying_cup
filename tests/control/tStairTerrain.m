classdef tStairTerrain < matlab.unittest.TestCase
    % Ground height and safe footholds from a stair model (stairTerrain, SCN-07).

    properties
        st      % 3 risers of 0.17 m, nosings at x = 1.00, 1.28, 1.56, ascent +x
    end

    methods (TestClassSetup)
        function setup(tc)
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            st = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
            st.detected = true; st.n_steps = int32(3); st.direction = [1; 0];
            st.landing_z = [0; 0.51];
            xs = [1.00 1.28 1.56];
            for k = 1:3
                st.riser_h(k) = 0.17;
                st.nosing(:, 1, k) = [xs(k); -0.5; 0.17 * k];
                st.nosing(:, 2, k) = [xs(k); 0.5; 0.17 * k];
            end
            st.tread_d(1:2) = 0.28;
            tc.st = st;
        end
    end

    methods (Test)
        function heightIsTheStepUnderThePoint(tc)
            x = [0.5 1.1 1.4 1.7 3.0];
            z = arrayfun(@(xi) stairTerrain([xi; 0.2], tc.st, 0.07, 0.07), x);
            tc.verifyEqual(z, [0 0.17 0.34 0.51 0.51], 'AbsTol', 1e-12);
        end

        function safeFootholdIsUnchanged(tc)
            [z, xy] = stairTerrain([1.14; 0.1], tc.st, 0.07, 0.07);
            tc.verifyEqual(xy, [1.14; 0.1], 'AbsTol', 1e-12);
            tc.verifyEqual(z, 0.17, 'AbsTol', 1e-12);
        end

        function footholdNearNosingMovesToTheClosestSafePoint(tc)
            [z, xy] = stairTerrain([1.30; 0.1], tc.st, 0.07, 0.07);   % 2 cm past nosing 2
            tc.verifyEqual(xy, [1.35; 0.1], 'AbsTol', 1e-12);
            tc.verifyEqual(z, 0.34, 'AbsTol', 1e-12);
            [z, xy] = stairTerrain([1.25; 0.1], tc.st, 0.07, 0.07);   % 3 cm before riser 2
            tc.verifyEqual(xy, [1.21; 0.1], 'AbsTol', 1e-12);
            tc.verifyEqual(z, 0.17, 'AbsTol', 1e-12);
        end

        function landingsHaveOneEdge(tc)
            [~, xy] = stairTerrain([0.97; 0], tc.st, 0.07, 0.07);     % bottom landing, 3 cm from riser 1
            tc.verifyEqual(xy(1), 0.93, 'AbsTol', 1e-12);
            [z, xy] = stairTerrain([1.58; 0], tc.st, 0.07, 0.07);     % top, 2 cm past the last nosing
            tc.verifyEqual(xy(1), 1.63, 'AbsTol', 1e-12);
            tc.verifyEqual(z, 0.51, 'AbsTol', 1e-12);
        end

        function noStairsIsFlatGround(tc)
            st = tc.st; st.detected = false;
            [z, xy] = stairTerrain([1.30; 0.1], st, 0.07, 0.07);
            tc.verifyEqual(z, 0);
            tc.verifyEqual(xy, [1.30; 0.1]);
        end

        function rotatedStairsUseTheirDirection(tc)
            st = tc.st; a = deg2rad(30); Rz = [cos(a) -sin(a); sin(a) cos(a)];
            st.direction = Rz * [1; 0];
            for k = 1:3
                for side = 1:2
                    st.nosing(1:2, side, k) = Rz * st.nosing(1:2, side, k);
                end
            end
            [z, xy] = stairTerrain(Rz * [1.30; 0.1], st, 0.07, 0.07);
            tc.verifyEqual(xy, Rz * [1.35; 0.1], 'AbsTol', 1e-12);
            tc.verifyEqual(z, 0.34, 'AbsTol', 1e-12);
        end
    end
end
