classdef tTableFix < matlab.unittest.TestCase
    % The robot's place at the table from the lidar (tableFit, tableFix, poseFix; FUN-05).
    methods (Test)
        function tableOutlineGivesThePlace(tc)
            % 20 frames, moved with a wrong pose: the correction puts the robot where it is
            p = defaultParams(); G = p.table; K = perceptionParams().fix; L = p.sensors.l2;
            rng(3); pB = [0; 0; 0.546]; yaw = deg2rad(2.2); e = [0.03; -0.04; 0.02];
            Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
            E.pos = [0 0 -0.05; G.x0 + G.len / 2, G.y0, G.h - G.thick / 2]; E.size = [20 20 0.1; G.len G.width G.thick];
            [seg, box] = robotOccluders(p.robot.q_stand(:)', pB, eye(3), [pB + [0.05; 0; 0.088], pB + [0.45; 0.35; 0.45]]);
            P = zeros(0, 3);
            for k = 1:K.frames
                for m = [p.sensors.lid_f, p.sensors.lid_r]
                    [pS, RS] = lidarPose(m, pB, eye(3)); pt = plantLidar(pS, RS, k, E, seg, box, L);
                    P = [P; (Rz * (RS * double(pt') + pS - pB) + pB + e)']; %#ok<AGROW>
                end
            end
            f = tableFit(P, K, G);
            tc.assertTrue(f.ok);
            c = [G.x0; G.y0]; seen = Rz(1:2, 1:2) * c + e(1:2);
            tc.verifyLessThan(norm(f.d(1:2) - (seen - c)), 0.02);
            tc.verifyEqual(f.d(3), yaw, 'AbsTol', deg2rad(0.7));
            tc.verifyEqual(f.z, e(3), 'AbsTol', 0.005);
        end

        function noTableNoFix(tc)
            f = tableFit(rand(500, 3), perceptionParams().fix, defaultParams().table);
            tc.verifyFalse(f.ok);
        end

        function correctionMovesTheWholeState(tc)
            % the full turn and shift after E.fix_n steps, the feet seen from the body unchanged
            E = estimationParams(); x = ekfState0(); x.init = true; x.p = [1; 2; 0.5]; x.v = [0.1; 0; 0];
            x.r = x.p + [0.4 0.4 -0.4 -0.4; -0.2 0.2 -0.2 0.2; -0.5 -0.5 -0.5 -0.5];
            fx = Simulink.Bus.createMATLABStruct('TableFixBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));
            fx.valid = true; fx.id = int32(1); fx.yaw = 0.04; fx.from = [2; 3; 0.02]; fx.to = [2.03; 2.95; 0];
            h = struct('id', int32(0), 'left', 0, 'yaw', 0, 'c', zeros(3, 1), 'd', zeros(3, 1));
            y = x;
            for k = 1:E.fix_n + 5, [y, h] = poseFix(y, h, fx, E); end
            Rz = [cos(0.04) -sin(0.04) 0; sin(0.04) cos(0.04) 0; 0 0 1];
            tc.verifyEqual(y.p, Rz * (x.p - fx.from) + fx.to, 'AbsTol', 1e-9);
            tc.verifyEqual(y.C' * (y.r - y.p), x.C' * (x.r - x.p), 'AbsTol', 1e-9);
            tc.verifyEqual(y.C, Rz * x.C, 'AbsTol', 1e-9);
        end
    end
end
