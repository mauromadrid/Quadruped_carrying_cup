function [cmd, sc] = armCarry(sc, t, cmd, est, ee, A, dt)
%ARMCARRY Arm command that holds the cup on its world-frame path (CARRY_CUP).
%   The planner's cup pose and twist (ee, 50 Hz) are extrapolated to t, then
%   turned into joint targets by inverse kinematics from the measured base
%   pose. The joint speeds contain the base's own velocity with opposite
%   sign, so the arm takes the body's bounce and sway out of the cup.
%   Torque feedforward: inertia on the target joint acceleration, the load
%   from the base's linear and angular acceleration and gravity (armMass B),
%   joint friction. The joint and base terms nearly cancel when the cup stands
%   still over a moving base, so both go through the same filter (C.tau_f);
%   without the angular term the arm over-drove every body rotation and the
%   cup shook 5 times harder than the body.
%   sc: armTaskInit().carry; A: armTaskParams().
%#codegen
C = A.carry;
qa = est.q(13:18);
RB = quatToR(est.q_WB);
if ~sc.active
    sc.q = qa; sc.qd = zeros(6, 1); sc.qdd = zeros(6, 1); sc.aB = zeros(3, 1);
    sc.w = est.w_B(:); sc.al = zeros(3, 1);
    sc.p = ee.p(:); sc.te = t;
end
if any(ee.p(:) ~= sc.p)
    sc.p = ee.p(:); sc.te = t;               % new planner sample
end
h = min(t - sc.te, C.t_hold);
pW = ee.p(:) + ee.twist(1:3) * h + ee.acc(1:3) * h^2 / 2;
vW = ee.twist(1:3) + ee.acc(1:3) * h;
wW = ee.twist(4:6);
th = wW * h;
RW = (eye(3) + [0 -th(3) th(2); th(3) 0 -th(1); -th(2) th(1) 0]) * quatToR(ee.q);
% cup pose and twist relative to the moving base, base frame
pD = RB' * (pW - est.p_WB(:));
RD = RB' * RW;
vD = RB' * (vW - est.v_WB(:)) - cross(est.w_B(:), pD);
wD = RB' * wW - est.w_B(:);
% Unfolding takes the wrist (joint 5) over the axis of joint 1: there a 2 mm
% sideways error swung joint 1 by 9 deg and spilled the water. Damp those two
% joints while the wrist is within C.r_sing of the axis.
[pT, RT] = armFk(sc.q, A.tcp);
rw = norm(pT(1:2) - (C.l_wrist + A.tcp(1)) * RT(1:2, 1) - [0.05; 0]);
dj = zeros(6, 1);
if rw < C.r_sing
    dj([1 5]) = C.d_sing * (1 - rw / C.r_sing)^2;
end
[q, qd] = armIkStep(sc.q, pD, RD, vD, wD, A.tcp, A.ik_iter, dj);
dq = q - sc.q;
if any(~isfinite(q)) || any(~isfinite(qd))
    q = sc.q; qd = zeros(6, 1);
elseif max(abs(dq)) > A.dq_max
    q = sc.q + dq * (A.dq_max / max(abs(dq)));
end
q = min(max(q, A.q_min), A.q_max);
qd = min(max(qd, -C.qd_max), C.qd_max);
if sc.active
    k = dt / (C.tau_f + dt);
    sc.qdd = sc.qdd + k * ((qd - sc.qd) / dt - sc.qdd);
    sc.aB = sc.aB + k * (est.a_WB(:) - sc.aB);
    sc.al = sc.al + k * ((est.w_B(:) - sc.w) / dt - sc.al);
end
sc.w = est.w_B(:);
sc.active = true;
sc.q = q;
sc.qd = qd;
cmd.q_des(13:18) = q;
cmd.qd_des(13:18) = qd;
cmd.kp(13:18) = C.kp;
cmd.kd(13:18) = C.kd;
[M, B] = armMass(qa, C.pay_mass, C.pay_com);
cmd.tau_ff(13:18) = (M + diag(A.rotor)) * sc.qdd + B * [RB' * (sc.aB + [0; 0; 9.81]); sc.al] ...
    + A.b_visc .* qd + A.tau_coul .* tanh(qd / 0.05);
end