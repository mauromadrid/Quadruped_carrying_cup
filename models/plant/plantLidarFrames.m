function [lf, lr] = plantLidarFrames(g, frame, P)
%PLANTLIDARFRAMES LidarFrameBus of the front and rear lidar from the true robot state.
%   g GroundTruthBus (pose, joints, TCP), frame counter, P plantParams
%   (with P.env from RT, see plantWithRun). Points are in the sensor frames.
%#codegen
s = g.state;
R = quatToR(s.q_WB);
mount = s.p_WB(:) + R * P.arm_mount(:);
[seg, box] = robotOccluders(s.q, s.p_WB, R, [mount, s.p_tcp(:)]);
% the table is one more brick (its legs and net are left out), below the floor when there is none
[Rf, f0] = playFrame(P.table);
E.pos = [P.env.pos; (f0 + Rf * [P.table.x0 + P.table.len / 2; P.table.y0; 0])' + [0, 0, P.tab(2) - P.table.thick / 2 - 50 * (P.tab(1) < 0.5)]];
E.size = [P.env.size; abs(Rf * [P.table.len; P.table.width; P.table.thick])'];     % along W's axes: the table stands square to them
lf = P.tpl.lidar;
lr = P.tpl.lidar;
[pS, RS] = lidarPose(P.lid_f, s.p_WB, R);
[pts, n] = plantLidar(pS, RS, frame, E, seg, box, P.l2);
lf.points(:) = 0;
lf.points(1:n, :) = pts;
lf.count = int32(n);
lf.sensor_id = SensorId.LID_F;
[pS, RS] = lidarPose(P.lid_r, s.p_WB, R);
[pts, n] = plantLidar(pS, RS, frame + 7919, E, seg, box, P.l2);
lr.points(:) = 0;
lr.points(1:n, :) = pts;
lr.count = int32(n);
lr.sensor_id = SensorId.LID_R;
end

function R = quatToR(qt)
q = qt(:) / norm(qt);
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y^2 + z^2), 2*(x*y - w*z),     2*(x*z + w*y)
     2*(x*y + w*z),     1 - 2*(x^2 + z^2), 2*(y*z - w*x)
     2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x^2 + y^2)];
end