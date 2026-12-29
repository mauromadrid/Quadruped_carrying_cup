function [tGo, t0] = launcherReady(tGo, t0, t, g, P)
%LAUNCHERREADY Launcher start in the mission: once the robot stands at the table.
%   The launcher's schedule starts (tGo = t) when the robot has stood in the play
%   frame (P.table.frame, within P.ready.xy and P.ready.yaw, slower than P.ready.v)
%   with the paddle in its hand for P.ready.t. Part of the course, like a person at
%   the launcher: the robot gets no signal, it sees the balls come.
%   tGo: start of the schedule, s (1e9: not yet); t0: standing there since, s.
%#codegen
if tGo < 1e8, return, end
s = g.state; f = P.table.frame; q = s.q_WB;
yaw = atan2(2 * (q(1) * q(4) + q(2) * q(3)), 1 - 2 * (q(3)^2 + q(4)^2)) - f(3);
there = s.held_object == ObjectId.PADDLE && norm([s.p_WB(1) - f(1), s.p_WB(2) - f(2)]) < P.ready.xy ...
    && abs(atan2(sin(yaw), cos(yaw))) < P.ready.yaw && norm(s.v_WB) < P.ready.v;
if ~there
    t0 = t;
elseif t - t0 >= P.ready.t
    tGo = t;
end
end
