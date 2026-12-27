function [s, c, vc, ac, R] = paddleRef(s, t, dt, ee, est, K)
%PADDLEREF Blade-centre reference at the control rate for a STRIKE ee_ref.
%   Receding-horizon minimum-jerk: every step a quintic from the current
%   reference (position, velocity, acceleration) to the planned blade
%   centre and velocity at ee.t_hit is evaluated one step ahead, so the
%   reference stays smooth when the 50 Hz planner moves the hit. With no hit
%   ahead, it returns to the home pose (ee.p, zero velocity) in K.t_return.
%   The blade normal follows the planned one through a first-order lag
%   (time constant K.tau_n). Outputs in W: centre c, velocity vc,
%   acceleration ac, TCP orientation R (z = blade normal).
%   The hit is latched K.t_latch before it (later planner updates ignored).
%   s: struct c, v, a, n, t_ret, init, cT, vf, t_hit, nT (armTaskInit);
%   K: arm-task parameters (armTaskParams).
%#codegen
Rt = quatToR(ee.q);
off = K.offset(:);
cT = ee.p(:) + Rt * off;                 % planned blade centre
nT = Rt(:, 3);
if ~s.init
    s.c = cT; s.v = zeros(3, 1); s.a = zeros(3, 1); s.n = Rt(:, 3);
    s.t_ret = t;
    s.init = true;
end
% Latch the hit in the last K.t_latch before it: a quintic re-planned to a
% moved target with little time left asks for huge accelerations.
% A hit first seen less than K.t_latch ahead is not taken (no time to reach it).
if ee.t_hit - t > K.t_latch
    s.cT = cT; s.vf = ee.twist(1:3); s.t_hit = ee.t_hit; s.nT = Rt(:, 3);
end
if s.t_hit > t + dt
    T = s.t_hit - t;
    vf = s.vf;
    cT = s.cT;
    nT = s.nT;
    s.t_ret = s.t_hit + K.t_return;
else
    T = s.t_ret - t;
    vf = zeros(3, 1);
    RB = quatToR(est.q_WB);              % no hit ahead: home blade centre
    yaw = atan2(RB(2, 1), RB(1, 1));
    Ry = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    cT = est.p_WB(:) + Ry * (K.tcp_home(:) + off);
    Rt = Ry;
    nT = Ry(:, 3);
end
if T > dt
    for i = 1:3
        [s.c(i), s.v(i), s.a(i)] = quinticStep(s.c(i), s.v(i), s.a(i), cT(i), vf(i), T, dt);
    end
else
    s.c = s.c + K.k_hold * (cT - s.c); % settle on the target
    s.v = zeros(3, 1); s.a = zeros(3, 1);
end
% blade normal: first-order lag toward the plan
a = min(dt / K.tau_n, 1);
s.n = s.n + a * (nT - s.n);
s.n = s.n / norm(s.n);
x = Rt(:, 1) - (Rt(:, 1)' * s.n) * s.n;
x = x / norm(x);
R = [x, cross(s.n, x), s.n];
c = s.c; vc = s.v; ac = s.a;
end

function [p, v, a] = quinticStep(p0, v0, a0, pf, vf, T, h)
% Quintic from (p0, v0, a0) at 0 to (pf, vf, 0) at T, evaluated at h.
c3 = (20 * (pf - p0) - (8 * vf + 12 * v0) * T - 3 * a0 * T^2) / (2 * T^3);
c4 = (30 * (p0 - pf) + (14 * vf + 16 * v0) * T + 3 * a0 * T^2) / (2 * T^4);
c5 = (12 * (pf - p0) - 6 * (vf + v0) * T - a0 * T^2) / (2 * T^5);
p = p0 + v0 * h + 0.5 * a0 * h^2 + c3 * h^3 + c4 * h^4 + c5 * h^5;
v = v0 + a0 * h + 3 * c3 * h^2 + 4 * c4 * h^3 + 5 * c5 * h^4;
a = a0 + 6 * c3 * h + 12 * c4 * h^2 + 20 * c5 * h^3;
end
