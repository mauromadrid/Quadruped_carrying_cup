function [ee, c] = cupPlan(c, t, est, pRef, vRef, yaw, yawRate, pitch, K, ee)
%CUPPLAN Cup path for CARRY_CUP: smooth in W, cup tilted like a waiter's tray.
%   The cup follows the base REFERENCE (no step-to-step sway) plus a carry
%   offset that turns with the reference heading and K.k_pitch of the pitch (nose up positive):
%   with the heading only, the nose-down body on the way down the stairs put
%   the wrist over the arm's first joint (singular) and the cup was lost. The
%   cup itself stays upright. Nose down, the cup is also carried further ahead (K.fwd_dn):
%   each body shift towards it folded the wrist to 8 cm from the first joint's axis,
%   the joint needed 2.4 rad/s, fell behind and the water swung (spill margin 0.24,
%   S17 down, seeds 16 and 19). Backward down the stairs, nose up, it is carried closer
%   (K.back_dn): the body shifts away from it there, the arm was stretched to 1 deg from
%   the stop of its joint 3, which went 9 % over its speed limit (mission, seeds 2 and 7). Then a third-order low-pass
%   w^3/(s + w)^3, so position, velocity and acceleration are continuous:
%       jerk = w^3 (u - p) - 3 w^2 v - 3 w a,   u = target + (3/w) target rate
%   (the rate term cancels the filter's lag at constant speed). c.d adds the
%   slow part of the base's tracking error, so the cup stays within reach.
%   Cup axis along the specific force of the planned motion, a + [0 0 g]: the
%   water surface then stays square to the cup (waiter motion, CUP-05).
%   Starts at the measured TCP and moves to the carry position in K.t_deploy
%   along a joint-space path (TCP of a blend from the start joints to
%   K.q_home): from the folded arm a straight line runs into the elbow stop.
%   c.ready: the cup has arrived; the planner does not walk before that.
%#codegen
w = K.w;
Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
pitch = K.k_pitch * pitch;
if ~c.init, c.th = pitch; end
% The planner ramps the pitch at a rate that switches on and off: smoothed
% here (K.w_th^2/(s + K.w_th)^2), or each switch is a step in cup tilt rate.
thdd = K.w_th^2 * (pitch - c.th) - 2 * K.w_th * c.thd;
pitch = c.th; pitchRate = c.thd;
c.thd = c.thd + thdd * K.dt;
c.th = c.th + c.thd * K.dt;
Ry = [cos(pitch) 0 -sin(pitch); 0 1 0; sin(pitch) 0 cos(pitch)];
fwd = K.fwd_dn * max(-pitch, 0);
if ~c.init
    c.p = est.p_tcp(:);
    c.q0 = est.q(13:18);
    c.e0 = Ry' * Rz' * (c.p - pRef) - armFk(c.q0) - [fwd; 0; 0];
    c.t0 = t;
    c.init = true;
end
off = carryOffset((t - c.t0) / K.t_deploy, c, K);
offd = (carryOffset((t - c.t0 + K.dt) / K.t_deploy, c, K) - off) / K.dt;
off(1) = off(1) + fwd;
% closer going down backward: critically damped, so that it starts and ends smoothly
goal = 0;
if Rz(:, 1)' * vRef(:) < -0.02, goal = K.back_dn * max(pitch, 0); end
off(1) = off(1) - c.bk; offd(1) = offd(1) - c.bkd;
bkdd = K.w_back^2 * (goal - c.bk) - 2 * K.w_back * c.bkd;
c.bk = c.bk + c.bkd * K.dt;
c.bkd = c.bkd + bkdd * K.dt;
if fwd > 0, offd(1) = offd(1) - K.fwd_dn * pitchRate; end
c.ready = t - c.t0 > K.t_deploy + K.t_settle;
c.d = c.d + (est.p_WB(:) - pRef - c.d) * (K.dt / K.tau_d);
rb = Ry * off;
r = Rz * rb;
tgt = pRef + r + c.d;
tgtd = vRef + Rz * (Ry * offd + pitchRate * [-rb(3); 0; rb(1)]) + yawRate * [-r(2); r(1); 0];
p = c.p; v = c.v; a = c.a;                 % published: the state at t, before the step
jerk = w^3 * (tgt + 3 / w * tgtd - c.p) - 3 * w^2 * c.v - 3 * w * c.a;
c.p = c.p + c.v * K.dt + c.a * K.dt^2 / 2 + jerk * K.dt^3 / 6;
c.v = c.v + c.a * K.dt + jerk * K.dt^2 / 2;
c.a = c.a + jerk * K.dt;
f = a + [0; 0; K.g];
z = f / norm(f);
zd = (z - c.z) / K.dt;
c.z = z;
x = Rz(:, 1) - (Rz(:, 1)' * z) * z;
x = x / norm(x);
ee.task = EeTask.CARRY_CUP;
ee.p = p;
ee.q = quatFromR([x, cross(z, x), z]);
ee.twist = [v; cross(z, zd) + yawRate * z];
ee.acc = [a; zeros(3, 1)];
end

function off = carryOffset(u, c, K)
% Cup offset from the base, reference base frame, at deploy phase u.
u = min(max(u, 0), 1);
b = u^3 * (10 - 15 * u + 6 * u^2);
off = armFk(c.q0 + b * (K.q_home(:) - c.q0)) + (1 - b) * c.e0;
end

function q = quatFromR(R)
% The cup stays within 90 deg of upright: pick the larger of w and z.
if R(1, 1) + R(2, 2) >= 0
    w = sqrt(max(1 + R(1, 1) + R(2, 2) + R(3, 3), 0)) / 2;
    q = [w; (R(3, 2) - R(2, 3)) / (4 * w); (R(1, 3) - R(3, 1)) / (4 * w); (R(2, 1) - R(1, 2)) / (4 * w)];
else
    k = sqrt(max(1 - R(1, 1) - R(2, 2) + R(3, 3), 0)) / 2;
    q = [(R(2, 1) - R(1, 2)) / (4 * k); (R(1, 3) + R(3, 1)) / (4 * k); (R(2, 3) + R(3, 2)) / (4 * k); k];
end
q = q / norm(q);
end