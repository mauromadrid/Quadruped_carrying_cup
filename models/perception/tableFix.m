function [fx, s] = tableFix(s, lf, lr, est, mission, P)
%TABLEFIX The robot's place at the table, from the table's outline in the lidar (FUN-05).
%   [fx, s] = tableFix(s, lf, lr, est, mission, P): 10 Hz. The estimator only adds up steps and
%   turns, so after a mission it is some cm and degrees off. Near the table with the paddle
%   in the hand, the lidar points at table height are collected for K.frames frames (moved
%   with the estimated pose), tableFit compares their outline with the known table, and
%   fx (TableFixBus) carries the shift and turn that put the estimate right: a point p
%   becomes Rz(fx.yaw) (p - fx.from) + fx.to. At most K.max fixes, none for a small error.
%#codegen
K = P.fix; G = P.table;
fx = s.fx; fx.t = est.t;
near = mission.grasp_target == ObjectId.PADDLE && est.gripper_q < P.grip_closed && ...
    norm(est.p_WB(1:2) - G.frame(1:2)') < K.near && s.fx.id < K.max;
if ~near || est.t < s.t_next
    s.n = 0; s.k = 0;
    return
end
[Rf, f0] = playFrame(G);
R = quatToR(est.q_WB);
s = add(s, lf, P.lid_f, est.p_WB, R, Rf, f0, P);
s = add(s, lr, P.lid_r, est.p_WB, R, Rf, f0, P);
s.k = s.k + 1;
if s.k < K.frames, return, end
f = tableFit(s.p(1:s.n, :), K, G);
s.n = 0; s.k = 0;
if ~f.ok, return, end
s.t_next = est.t + K.wait;
if norm([f.d(1:2); f.z]) < K.small || norm([f.d(1:2); f.z]) > K.large || abs(f.d(3)) > K.turn
    if abs(f.d(3)) < K.small_yaw || norm([f.d(1:2); f.z]) > K.large || abs(f.d(3)) > K.turn, return, end
end
c0 = [G.x0; G.y0; 0];
s.fx.id = s.fx.id + int32(1);
s.fx.valid = true;
s.fx.yaw = -f.d(3);
s.fx.from = f0 + Rf * (c0 + [f.d(1:2); f.z]);
s.fx.to = f0 + Rf * c0;
fx = s.fx; fx.t = est.t;
end

function s = add(s, fr, mnt, pB, R, Rf, f0, P)
K = P.fix; G = P.table;
[pS, RS] = lidarPose(mnt, pB, R);
for k = 1:double(fr.count)
    if s.n >= size(s.p, 1), return, end
    w = RS * double(fr.points(k, :))' + pS;
    if abs(w(3) - G.h) > 0.15, continue, end
    p = Rf' * (w - f0);
    if p(1) < G.x0 - 0.35 || p(1) > G.x0 + K.len + 0.35 || abs(p(2) - G.y0) > G.width / 2 + 0.35, continue, end
    s.n = s.n + 1;
    s.p(s.n, :) = p';
end
end
