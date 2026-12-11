classdef tSloshModel < matlab.unittest.TestCase
    %TSLOSHMODEL Unit tests of the cup slosh pendulum (models/plant/plantSlosh.m)
    %   against requirements 1.4: first mode ~3.4 Hz, a static tilt of
    %   26.6 deg reaches the freeboard, the surface stays level under a pure
    %   cup rotation, and the surface settles normal to the specific force.

    properties
        P
    end

    methods (TestClassSetup)
        function params(tc)
            tc.P = plantParams();
            tc.P.cup.held = true;
        end
    end

    methods (Test)
        function firstModeFrequency(tc)
            tc.verifyEqual(tc.P.cup.wn / (2 * pi), 3.38, 'AbsTol', 0.05);
            % Free oscillation from a small initial tilt: measured period.
            cup = cupAtRest();
            [t, x] = ode45(@(t, x) plantSlosh(x, cup, tc.P), [0 3], [0.05; 0; 0; 0]);
            zc = t(diff(sign(x(:, 1))) ~= 0);
            f = 1 / (2 * mean(diff(zc)));
            tc.verifyEqual(f, tc.P.cup.wn / (2 * pi), 'RelTol', 0.02);
        end

        function staticTiltOf26DegReachesFreeboard(tc)
            psi = atan(tc.P.cup.freeboard / tc.P.cup.R);
            tc.verifyEqual(rad2deg(psi), 26.57, 'AbsTol', 0.05);
            [~, out] = plantSlosh([psi; 0; 0; 0], cupAtRest(), tc.P);
            tc.verifyEqual(out(6), tc.P.cup.freeboard, 'RelTol', 1e-9);
        end

        function surfaceSettlesNormalToSpecificForce(tc)
            % Constant 2 m/s^2 forward acceleration: surface tilts by atan(2/g).
            cup = cupAtRest();
            cup(14) = 2;
            [~, x] = ode45(@(t, x) plantSlosh(x, cup, tc.P), [0 20], zeros(4, 1));
            % The surface normal leans forward (+ about y): water piles up at the back.
            tc.verifyEqual(x(end, 2), atan2(2, tc.P.g), 'AbsTol', 1e-3);
            tc.verifyEqual(x(end, 1), 0, 'AbsTol', 1e-6);
        end

        function pureRotationLeavesSurfaceLevel(tc)
            % Cup rotating at 1 rad/s about its x axis, for a short time:
            % the surface tilts by -angle relative to the cup.
            cup = cupAtRest();
            cup(11) = 1;
            [~, x] = ode45(@(t, x) plantSlosh(x, cup, tc.P), [0 0.01], zeros(4, 1));
            tc.verifyEqual(x(end, 1), -0.01, 'RelTol', 0.02);
        end

        function noDynamicsWhenNotHeld(tc)
            P = tc.P;
            P.cup.held = false;
            cup = cupAtRest();
            cup(14) = 5;
            dx = plantSlosh(zeros(4, 1), cup, P);
            tc.verifyEqual(dx, zeros(4, 1));
        end
    end
end

function cup = cupAtRest()
% [Q; p; v; w; a] of a level cup at rest.
cup = [1; 0; 0; 0; zeros(12, 1)];
end
