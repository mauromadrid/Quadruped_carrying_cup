function [x, h] = poseFix(x, h, fx, E)
%POSEFIX Shift and turn the filter state by a correction of the robot's place (tableFix).
%   [x, h] = poseFix(x, h, fx, E): fx TableFixBus, a point p becomes
%   Rz(fx.yaw) (p - fx.from) + fx.to. Leg odometry cannot see the place and the heading,
%   so moving the whole state (base, velocity, attitude, feet) leaves the filter's own
%   measurements unchanged. Spread over E.fix_n steps: a jump would jerk the body.
%   h: struct id (last fix taken), left (steps to go), yaw, c, d (one step of it).
%#codegen
if fx.valid && fx.id ~= h.id && h.left == 0 && x.init
    h.id = fx.id; h.left = E.fix_n;
    h.yaw = fx.yaw / E.fix_n; h.d = (fx.to - fx.from) / E.fix_n; h.c = fx.from;
end
if h.left == 0, return, end
c = cos(h.yaw); s = sin(h.yaw); Rz = [c -s 0; s c 0; 0 0 1];
x.p = Rz * (x.p - h.c) + h.c + h.d;
x.r = Rz * (x.r - repmat(h.c, 1, 4)) + repmat(h.c + h.d, 1, 4);
x.v = Rz * x.v;
x.C = Rz * x.C;
h.c = h.c + h.d;
h.left = h.left - 1;
end
