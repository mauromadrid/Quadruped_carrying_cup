function [o, c] = cupStep(o, s, est, E)
%CUPSTEP Cup state estimate (CupStateBus) from the cup IMU and the base EKF.
%   Cup pose: the cup frame is the TCP frame, so it is the TCP pose of est
%   (RobotStateBus). Specific force and waiter error: cup accelerometer.
%   Slosh: first-mode pendulum (same model as plantSlosh.m) driven by the
%   measured specific force and rate,
%       s_dot = -wn^2 (|f|/g) sin(psi - psi_eq) - 2 zeta wn s,  psi_dot = s - w
%   integrated over each sample with RK4 and linearly interpolated inputs.
%   No sensor sees the water, so nothing corrects the pendulum: a start error
%   only decays with the damping (time constant 1/(zeta wn)), and errors in
%   wn and zeta stay in the estimate. It starts at the first valid base
%   estimate with the water settled: surface at rest and level in W, from the
%   estimated attitude. Not from the accelerometer: a run starts with a short
%   drop, where the specific force is ~0 and its direction is only noise.
%   Active while the cup is in the hand: held from the start (s.holding), or picked up
%   (est.held_object, from the arm torques, heldCup.m).
%#codegen
K = E.cup;
c = E.tpl.cup;
c.t = s.t;
c.valid = est.valid;
holding = s.holding || est.held_object == ObjectId.CUP;
c.active = holding;
c.p_cup = est.p_tcp;
c.q_cup = est.q_tcp;
f = s.cup_imu_acc;
w = s.cup_imu_gyro;
R = quatToR(est.q_tcp);
c.f_spec_cup = R * f;
c.waiter_err = atan2(norm(f(1:2)), f(3));
if ~holding
    o = cupInit();
    c.spill_margin_est = 1;
    return
end
if ~o.init
    if est.valid
        o.psi = psiEq(R' * [0; 0; 1]);
        o.s = zeros(2, 1);
        o.init = true;
    end
else
    h = E.dt;
    fm = (o.f + f) / 2;
    wm = (o.w + w) / 2;
    x = [o.psi; o.s];
    k1 = deriv(x, o.f, o.w, K, E.g);
    k2 = deriv(x + h / 2 * k1, fm, wm, K, E.g);
    k3 = deriv(x + h / 2 * k2, fm, wm, K, E.g);
    k4 = deriv(x + h * k3, f, w, K, E.g);
    x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    o.psi = x(1:2);
    o.s = x(3:4);
end
o.f = f;
o.w = w;
c.slosh_ang = o.psi;
c.slosh_rate = o.s - w(1:2);
c.wall_rise_est = K.R * tan(min(norm(o.psi), 1.4));
c.spill_margin_est = 1 - c.wall_rise_est / K.freeboard;
end

function dx = deriv(x, f, w, K, g)
dx = [x(3:4) - w(1:2);
      -K.wn^2 * norm(f) / g * sin(x(1:2) - psiEq(f)) - 2 * K.zeta * K.wn * x(3:4)];
end

function p = psiEq(f)
p = [atan2(-f(2), f(3)); atan2(f(1), f(3))];
end