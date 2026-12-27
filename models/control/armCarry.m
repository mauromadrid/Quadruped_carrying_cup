function [cmd, sc] = armCarry(sc, t, cmd, est, ee, A, dt, fh, slosh_rate)
%ARMCARRY Arm command that holds the cup on its world-frame path (CARRY_CUP).
%   The planner's cup pose and twist (ee, 50 Hz) are extrapolated to t, then
%   turned into joint targets by inverse kinematics from the measured base
%   pose. The joint speeds contain the base's own velocity with opposite
%   sign, so the arm takes the body's bounce and sway out of the cup.
%   Torque feedforward: gravity and joint friction. The inertia and base
%   acceleration terms (armMass) are scaled by C.k_dyn, now 0; used together
%   they need the same filter (C.tau_f), since they nearly cancel.
%   fh (optional, t_touchdown of the legs): the joint PD is loose around every
%   planned landing, so the jolt is not passed on. Not around liftoffs: they
%   have no jolt, and the loose arm added one (S17 replays).
%   The torque the PD gave just before is held meanwhile: without it the
%   joints fell behind (wrist 49 mrad) and snapped back with the stiffness,
%   which tilted the cup's specific force by 17 deg.
%   The base pose used here is smoothed (C.tau_base): the EKF's position and
%   angles jitter by tenths of a mm at 5 to 12 Hz while trotting, the hand
%   followed them and shook the cup with up to 1 m/s^2.
%   slosh_rate (optional, [2x1] rad/s, CupStateBus): the hand moves a few mm
%   against the estimated swing of the water, like a damper: hand acceleration
%   2 C.zeta_w g / C.wn_w times the swing rate, high-passed (C.w_wash) so that
%   the hand returns to its path.
%   sc: armTaskInit().carry; A: armTaskParams().
%#codegen
C = A.carry;
qa = est.q(13:18);
if ~sc.active
    sc.q = qa; sc.qd = zeros(6, 1); sc.qdd = zeros(6, 1); sc.aB = zeros(3, 1);
    sc.w = est.w_B(:); sc.al = zeros(3, 1); sc.tau_pd = zeros(6, 1);
    sc.p = ee.p(:); sc.te = t;
    sc.pB = est.p_WB(:); sc.qB = est.q_WB(:);
    sc.pw = zeros(3, 1); sc.vw = zeros(3, 1);
end
[sc.pB, sc.qB] = smoothBase(sc.pB, sc.qB, est, dt, C.tau_base);
RB = quatToR(sc.qB);
fresh = any(ee.p(:) ~= sc.p) && sc.active;
if any(ee.p(:) ~= sc.p)
    sc.p = ee.p(:); sc.te = t;               % new planner sample
end
h = min(t - sc.te, C.t_hold);
pW = ee.p(:) + ee.twist(1:3) * h + ee.acc(1:3) * h^2 / 2;
vW = ee.twist(1:3) + ee.acc(1:3) * h;
wW = ee.twist(4:6);
th = wW * h;
RW = (eye(3) + [0 -th(3) th(2); th(3) 0 -th(1); -th(2) th(1) 0]) * quatToR(ee.q);
% Blend every new planner sample in over C.t_blend: its tilt rate steps at
% 50 Hz, and the step in joint speed shoved the cup through the damping.
if fresh
    sc.op = sc.pr + sc.vr * dt - pW;
    sc.ov = sc.vr - vW;
    sc.ow = sc.wr - wW;
    E = sc.Rr * RW';
    sc.oth = [E(3, 2) - E(2, 3); E(1, 3) - E(3, 1); E(2, 1) - E(1, 2)] / 2 + sc.wr * dt;
end
b = max(1 - (t - sc.te) / C.t_blend, 0);
pW = pW + b * sc.op;
vW = vW + b * sc.ov;
wW = wW + b * sc.ow;
th = b * sc.oth;
RW = (eye(3) + [0 -th(3) th(2); th(3) 0 -th(1); -th(2) th(1) 0]) * RW;
sc.pr = pW; sc.vr = vW; sc.wr = wW; sc.Rr = RW;
if nargin > 8 && C.zeta_w > 0
    [~, RT] = armFk(qa, A.tcp);
    Rc = RB * RT;                            % cup axes, W
    a = 2 * C.zeta_w * 9.81 / C.wn_w * (Rc(:, 2) * slosh_rate(1) - Rc(:, 1) * slosh_rate(2));
    a = [a(1:2); 0] * min(1, C.a_wmax / max(norm(a(1:2)), 1e-9));
    sc.vw = sc.vw + (a - 2 * 0.7 * C.w_wash * sc.vw - C.w_wash^2 * sc.pw) * dt;
    sc.pw = sc.pw + sc.vw * dt;
    pW = pW + sc.pw;
    vW = vW + sc.vw;
end
% cup pose and twist relative to the moving base, base frame
pD = RB' * (pW - sc.pB);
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
g = 1;
if nargin > 7
    for ev = fh.t_touchdown(:)'
        if ev - t >= 0 && ev - t <= C.t_pre
            sc.t_ev = ev;                   % kept after the event: the planner moves on to the next step
        end
    end
    if sc.t_ev >= 0
        out = max([sc.t_ev - C.t_pre - t, t - sc.t_ev - C.t_post, 0]);   % s outside the window
        g = C.g_soft + (1 - C.g_soft) * min(out / C.t_ramp, 1);
    end
end
cmd.kp(13:18) = g * C.kp;
cmd.kd(13:18) = g * C.kd;
[M, B] = armMass(qa, C.pay_mass, C.pay_com);
if C.tau_hold > 0 && g >= 1
    sc.tau_pd = sc.tau_pd + dt / (C.tau_hold + dt) * (C.kp .* (q - qa) + C.kd .* (qd - est.qd(13:18)) - sc.tau_pd);
end
% C.k_dyn: share of the torque that counters the base's acceleration. It comes
% a few ms after a foot impact and then pushes the cup instead of holding it.
cmd.tau_ff(13:18) = (1 - g) * sc.tau_pd + C.k_dyn * ((M + diag(A.rotor)) * sc.qdd + B * [RB' * sc.aB; sc.al]) ...
    + B * [RB' * [0; 0; 9.81]; zeros(3, 1)] ...
    + A.b_visc .* qd + A.tau_coul .* tanh(qd / C.w_coul);
end

function [p, q] = smoothBase(p, q, est, dt, tau)
% Base pose from the integrated velocity and gyro, pulled to the estimate with time constant tau.
if tau <= dt
    p = est.p_WB(:); q = est.q_WB(:);
    return
end
k = dt / tau;
p = p + est.v_WB(:) * dt;
p = p + k * (est.p_WB(:) - p);
w = est.w_B(:) * dt / 2;
q = q + [-q(2:4)' * w; q(1) * w + cross(q(2:4), w)];
qe = est.q_WB(:);
if q' * qe < 0
    qe = -qe;                                % q and -q are the same rotation
end
q = q + k * (qe - q);
q = q / norm(q);
end
