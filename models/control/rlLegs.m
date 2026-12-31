function [cmd, s] = rlLegs(s, t, cmd, est, mission, stairs, P)
%RLLEGS Leg commands from the policy trained in MuJoCo for the stairs (rlLegsParams).
%   Every P.dt the network turns body state, joint state, its last output and the
%   step heights around the body into 12 joint targets; in between they are held, and
%   the joint springs (P.kp, P.kd) follow them. Same inputs and order as in training
%   (b2z1-rl/env.py): gravity direction, turn rate, body speed, command, joint angles
%   and speeds, last output, heights. The arm's command stays as it is.
%   Two networks: 1 walks forward and up the stairs, 2 backward and down the same
%   stairs, chosen for each new goal by whether it lies ahead or behind.
%   Command: P.v(k) along the goal's heading until P.d_stop behind the
%   goal line, slower over the last stretch (P.k_end, P.v_end) (at the line itself a rear foot could stand on the last edge), turning back to the
%   lane through the goal. Heights: from the perceived stairs (stairGuard keeps the
%   last good model), before that the ground under the feet at the start.
%   The policy takes over with GaitType.LEARNED, at P.t0 at the earliest, with the cup
%   once the arm has unfolded (s.go); until then controller W stands. With any other
%   gait W has the legs again, its commands fading in over P.t_blend.
%   s: rlLegsInit.
%#codegen
if ~s.init, s.init = true; s.z0 = mean(est.p_feet(3, :)) - P.r_foot; end
if ~s.on
    if t < P.t0 || ~s.go || mission.gait ~= GaitType.LEARNED
        if t < s.t_off + P.t_blend                      % back to controller W: its commands fade in
            b = (t - s.t_off) / P.t_blend; j = 1:12;
            cmd.q_des(j) = b * cmd.q_des(j) + (1 - b) * s.q_des; cmd.qd_des(j) = b * cmd.qd_des(j); cmd.tau_ff(j) = b * cmd.tau_ff(j);
            cmd.kp(j) = b * cmd.kp(j) + (1 - b) * P.kp; cmd.kd(j) = b * cmd.kd(j) + (1 - b) * P.kd;
        end
        return
    end
    s.on = true; s.t_next = t; s.a = zeros(12, 1);
elseif mission.gait ~= GaitType.LEARNED
    s.on = false; s.t_off = t; s.q_des = P.qs + 0.25 * s.a;
end
if t >= s.t_next - 1e-6
    s.t_next = s.t_next + P.dt;
    [stairs, s.guard] = stairGuard(s.guard, stairs, est.p_feet, est.contact(:), P);
    R = quatToR(est.q_WB); q = est.q_WB(:); yaw = atan2(2 * (q(1) * q(4) + q(2) * q(3)), 1 - 2 * (q(3)^2 + q(4)^2));
    g = mission.goal_pose(:); d = est.p_WB(1:2) - g(1:2); d = d(:);
    along = cos(g(4)) * d(1) + sin(g(4)) * d(2); side = -sin(g(4)) * d(1) + cos(g(4)) * d(2);
    if any(g(1:2) ~= s.goal), s.goal = g(1:2); s.k = 1 + double(along > P.d_back); end
    n = s.k; dir = 3 - 2 * n; N = P.net(n);         % dir: 1 forward, -1 backward
    rest = P.d_stop - dir * along; vx = dir * min(P.v(n), max(P.v_end, rest * P.k_end)); if rest < 0, vx = 0; end
    ey = yaw - g(4); ey = atan2(sin(ey), cos(ey));
    wz = min(max(-ey - 0.5 * dir * side, -0.5), 0.5);
    h = zeros(size(P.gx, 2) * numel(P.gy), 1); k = 0;
    for i = 1:size(P.gx, 2)
        for j = 1:numel(P.gy)
            k = k + 1;
            xy = est.p_WB(1:2) + [cos(yaw) * P.gx(n, i) - sin(yaw) * P.gy(j); sin(yaw) * P.gx(n, i) + cos(yaw) * P.gy(j)];
            z = stairTerrain(xy, stairs, 0, 0, 0, s.z0);
            h(k) = min(max(z - est.p_WB(3) + 0.56, -1), 1);
        end
    end
    % the turn command and the yaw-free inputs are the same for any lane heading
    o = [-R(3, :)'; 0.25 * est.w_B(:); R' * est.v_WB(:); 2 * vx; 0; wz; est.q(1:12) - P.qs; 0.05 * est.qd(1:12); s.a; 3 * h];
    o = elu(N.W1 * o + N.b1); o = elu(N.W2 * o + N.b2); o = elu(N.W3 * o + N.b3);
    s.a = min(max(N.W4 * o + N.b4, -4), 4);
end
cmd.q_des(1:12) = P.qs + 0.25 * s.a; cmd.qd_des(1:12) = 0; cmd.tau_ff(1:12) = 0;
cmd.kp(1:12) = P.kp; cmd.kd(1:12) = P.kd;
end

function y = elu(x)
y = x; k = x < 0; y(k) = exp(x(k)) - 1;
end
