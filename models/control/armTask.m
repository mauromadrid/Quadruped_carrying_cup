function [cmd, sa, info] = armTask(sa, t, cmd, est, ee, P, fh)
%ARMTASK Arm command for a task-space ee_ref (fun task STRIKE), applied on
%   top of the leg/arm command of controller D or W.
%   STRIKE: blade-centre reference from paddleRef (minimum jerk to the
%   planned hit), TCP pose to joint targets by damped inverse kinematics
%   warm-started from the last targets (armIkStep, joints kept inside their
%   limits), joint speed feedforward J^-1 v, stiff joint PD and inverse-
%   dynamics feedforward (armGravity, armMass, rotor inertia, joint friction).
%   CARRY_CUP: cup held on its world-frame path (armCarry). Other tasks: the
%   command is left as it is (posture hold) and the task state resets.
%   fh: FootholdPlanBus (step times, for armCarry).
%   sa: armTaskInit(); P.arm: controller arm-task parameters.
%#codegen
A = P.arm;
info = struct('err', zeros(2, 1), 'c', zeros(3, 1));
qa = est.q(13:18);
RB = quatToR(est.q_WB);
if ee.task == EeTask.CARRY_CUP
    sa.active = false;
    sa.ref.init = false;
    [cmd, sa.carry] = armCarry(sa.carry, t, cmd, est, ee, A, P.dt, fh);
    return
end
sa.carry.active = false;
if ee.task ~= EeTask.STRIKE
    sa.active = false;
    sa.ref.init = false;
    return
end
if ~sa.active
    % start from where the arm is: reference from the measured TCP
    sa.q = qa;
    sa.qd = zeros(6, 1);
    [pT, RT] = armFk(qa, A.tcp);
    sa.ref.c = est.p_WB(:) + RB * (pT + RT * A.offset(:));
    sa.ref.v = zeros(3, 1); sa.ref.a = zeros(3, 1);
    sa.ref.n = RB * RT(:, 3);
    sa.ref.t_ret = t + A.t_deploy;
    sa.ref.t_hit = 0;
    sa.ref.init = true;
    sa.active = true;
end
[sa.ref, c, vc, ~, Rw] = paddleRef(sa.ref, t, P.dt, ee, est, A);
% TCP target in base_link
pD = RB' * (c - Rw * A.offset(:) - est.p_WB(:));
RD = RB' * Rw;
vD = RB' * vc;
[q, qd, err] = armIkStep(sa.q, pD, RD, vD, zeros(3, 1), A.tcp, A.ik_iter);
% joint targets move at most A.dq_max per step (an IK jump is cut short)
dq = q - sa.q;
if any(~isfinite(q))
    q = sa.q; qd = zeros(6, 1);
elseif max(abs(dq)) > A.dq_max
    q = sa.q + dq * (A.dq_max / max(abs(dq)));
end
q = min(max(q, A.q_min), A.q_max);
sa.q = q;
cmd.q_des(13:18) = q;
cmd.qd_des(13:18) = qd;
cmd.kp(13:18) = A.kp;
cmd.kd(13:18) = A.kd;
% inverse-dynamics feedforward: gravity, link + rotor inertia on the
% reference joint acceleration, joint damping and friction (Coriolis left out)
qdd = (qd - sa.qd) / P.dt;
sa.qd = qd;
cmd.tau_ff(13:18) = armGravity(qa, RB' * [0; 0; -9.81], A.pay_mass, A.pay_com) ...
    + (armMass(qa, A.pay_mass, A.pay_com) + diag(A.rotor)) * qdd ...
    + A.b_visc .* qd + A.tau_coul .* tanh(qd / 0.05);
info.err = err;
info.c = c;
end
