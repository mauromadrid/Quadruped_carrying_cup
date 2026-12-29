function [cmd, sa, info] = armTask(sa, t, cmd, est, ee, P, fh, cup)
%ARMTASK Arm command for a task-space ee_ref (fun task STRIKE), applied on
%   top of the leg/arm command of controller D or W.
%   STRIKE: blade-centre reference from paddleRef (minimum jerk to the
%   planned hit), TCP pose to joint targets by damped inverse kinematics
%   warm-started from the last targets (armIkStep, joints kept inside their
%   limits), joint speed feedforward J^-1 v, stiff joint PD and inverse-
%   dynamics feedforward (armGravity, armMass, rotor inertia, joint friction).
%   CARRY_CUP: cup held on its world-frame path (armCarry). GRASP (pick-up,
%   graspPlan): TCP pose reference by the same inverse kinematics, gripper open
%   until the plan's close phase (ee.t_hit = phase >= 3), payload in the
%   feedforward once the gripper is closed. Other tasks: the
%   command is left as it is (posture hold) and the task state resets.
%   fh: FootholdPlanBus (step times), cup: CupStateBus (swing of the water), both for armCarry.
%   sa: armTaskInit(); P.arm: controller arm-task parameters.
%#codegen
A = P.arm;
info = struct('err', zeros(2, 1), 'c', zeros(3, 1));
qa = est.q(13:18);
RB = quatToR(est.q_WB);
if ee.task == EeTask.CARRY_CUP
    sa.active = false; sa.back = false;
    sa.ref.init = false;
    [cmd, sa.carry] = armCarry(sa.carry, t, cmd, est, ee, A, P.dt, fh, cup.slosh_rate(:) * double(cup.active));
    return
end
sa.carry.active = false;
if ee.task == EeTask.GRASP && any(ee.p(:) ~= 0)   % a zero pose: the plan has no reference yet
    if ~sa.active
        sa.q = qa;
        sa.t0 = t;
        sa.qik = A.grasp_seed(:);            % IK starts in the elbow-up branch that reaches the pedestal
        if ee.t_hit >= 2, sa.qik = qa; end   % letting go of the cup (placePlan): from where the arm is, not over the cup
        sa.qd = zeros(6, 1);
        sa.active = true;
    end
    sa.back = true;                          % whatever comes next, but CARRY_CUP, starts from here
    sa.ref.init = false;
    pD = RB' * (ee.p(:) - est.p_WB(:));
    RD = RB' * quatToR(ee.q);
    vD = RB' * ee.twist(1:3);
    [qi, qd, err] = armIkStep(sa.qik, pD, RD, vD, zeros(3, 1), A.tcp, A.ik_iter);
    if any(~isfinite(qi))
        qi = sa.qik; qd = zeros(6, 1);
    end
    sa.qik = min(max(qi, A.grasp_q_min), A.grasp_q_max);   % joint 1 kept on the pedestal's side: one posture branch
    dq = sa.qik - sa.q;                      % the command follows the IK solution at most A.dq_max a step
    dqm = A.dq_max;
    if ee.t_hit < 3                          % empty hand: slower. Not with the cup: this cut the 50 Hz steps of the path and shook it
        dqm = A.grasp_dq * min((t - sa.t0) / A.grasp_ramp, 1);
    end
    if max(abs(dq)) > dqm
        dq = dq * (dqm / max(abs(dq)));
        qd = zeros(6, 1);
    end
    q = sa.q + dq;
    if ee.t_hit < 3
        % empty hand: the speed of the command itself, smoothed. The path's speed, zeroed whenever the step was cut,
        % switched on and off at every 50 Hz sample, and its derivative asked for full torque each time
        qd = sa.qd + min(P.dt / A.grasp_tau, 1) * ((q - sa.q) / P.dt - sa.qd);
    end
    sa.q = q;
    cmd.q_des(13:18) = q;
    cmd.qd_des(13:18) = qd;
    cmd.kp(13:18) = A.kp;
    cmd.kd(13:18) = A.kd;
    if ee.t_hit >= 5                         % moving to the carry position: the carry task's gains, no step at the hand-over
        cmd.kp(13:18) = A.carry.kp;
        cmd.kd(13:18) = A.carry.kd;
    end
    qdd = (qd - sa.qd) / P.dt;
    if ee.t_hit < 3, qdd = zeros(6, 1); end
    sa.qd = qd;
    m = 0;
    if ee.t_hit >= 3 && est.gripper_q < A.grip_closed
        m = A.carry.pay_mass;                 % the cup is in the hand
    end
    cmd.tau_ff(13:18) = armGravity(qa, RB' * [0; 0; -9.81], m, A.carry.pay_com) ...
        + (armMass(qa, m, A.carry.pay_com) + diag(A.rotor)) * qdd ...
        + A.b_visc .* qd + A.tau_coul .* tanh(qd / 0.05);
    cmd.gripper_cmd = A.grip_open * double(ee.t_hit < 3);
    info.err = err;
    info.c = ee.p(:);
    return
end
if ee.task ~= EeTask.STRIKE
    if sa.back                               % after a pick-up without the cup: fold slowly, not in one swing
        dq = cmd.q_des(13:18) - sa.q;
        sa.q = sa.q + dq * min(A.fold_dq / max(max(abs(dq)), 1e-9), 1);
        sa.back = max(abs(dq)) > A.fold_dq;
        cmd.q_des(13:18) = sa.q;
    end
    sa.active = false;
    sa.ref.init = false;
    sa.sw.init = false;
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
sa.back = true;                              % after the game: fold slowly from here
if ee.w_task(4) == 0                         % the hand may turn: swing in joint space (returns)
    [sa.sw, q, qd, qdd] = swingRef(sa.sw, t + A.swing.t_lead, P.dt, ee, est, qa, A);
    sa.q = q; sa.qd = qd;
    cmd.q_des(13:18) = q;
    cmd.qd_des(13:18) = qd;
    cmd.kp(13:18) = A.swing.kp;
    cmd.kd(13:18) = A.swing.kd;
    cmd.tau_ff(13:18) = armGravity(qa, RB' * [0; 0; -9.81], A.pay_mass, A.pay_com) ...
        + (armMass(qa, A.pay_mass, A.pay_com) + diag(A.rotor)) * qdd ...
        + armCoriolis(qa, qd, A.pay_mass, A.pay_com) ...
        + A.swing.b_visc .* qd + A.tau_coul .* tanh(qd / 0.05);
    return
end
sa.sw.init = false;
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
