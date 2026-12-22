function P = controlDParams()
%CONTROLDPARAMS Parameters of the decoupled baseline controller D.
%   Legs: joint PD to inverse-kinematics targets (stance feet held where they
%   landed, relative to the reference body pose; swing feet on a world-frame
%   trajectory) plus stance torques J' f from a virtual-model force
%   distribution. Arm: joint PD on the nominal posture with gravity
%   feedforward. The arm is not coordinated with the legs (decoupled).
p = defaultParams();
st = standCmd();
P.q_stand = p.robot.q_stand(:);
P.mass = robotMass();
P.g = 9.81;
P.kp_stance = 40;   P.kd_stance = 3;    % stance: mostly force control, weak joint PD
P.kp_swing = 200;   P.kd_swing = 5;
P.k_vff_swing = 1.0;  % swing joint speed feedforward from the foot path (0 = off)
P.lock_level = false; % true: ignore swing target updates onto another tread level
P.k_aff_swing = 0;    % swing joint acceleration feedforward (0 = off): 1 lands the feet within 1 cm of the plan, but the stair crawl was tuned with the old 5-8 cm overshoot and fell (G3 notes)
P.I_leg = [0.27; 0.28; 0.13];  % kg m^2, hip/thigh/calf inertia incl. 0.1 rotor armature (diagonal of the leg mass matrix)
P.b_leg = [1; 1; 1];  % N m s/rad, joint viscous damping (motor model)
P.td_depth = 0.02;   % m, swing target ends this far below the planned foothold
P.td_preload = 0.005; % m, stance anchor below the ground
P.stance_meas = false; % stance joint PD: false = feet relative to the reference body pose (also moves the body), true = hold the feet where they stand
P.td_wait = 0;        % s, a late foot keeps lowering for up to this long until it touches the ground (0 = off: stance from the planned time)
P.td_vz = 0.2;        % m/s, lowering speed of the target of a late foot
P.keep_wrench = false; % the standing feet take over the planned force of a foot that has just lifted (W only)
P.load_rate = 0;      % N/s, a foot takes and gives up its load at most this fast while the other three stand (W only, 0 = off)
P.u_freeze = 0.6;     % swing phase after which the target stops following the planner
P.u_xy = [0.1 0.8];   % swing phase window of the horizontal motion
P.step_dz = 0.04;     % m, touchdown this much above/below liftoff is a step (stairs)
P.u_up = 0.45;        % step up: height reached by this swing phase
P.u_xy_up = [0.3 0.85];  % step up: horizontal motion window
P.fast_T = 0;             % s, swings shorter than this use the *_fast step-up shape (0: never)
P.u_up_fast = P.u_up; P.u_xy_up_fast = P.u_xy_up; P.apex_up_fast = 0.08;
P.u_dn = 0.5;         % step down: lowering starts at this swing phase
P.u_xy_dn = [0.1 0.6];   % step down: horizontal motion window
P.u_lift_dn = 0.15;      % step down: clearance reached by this swing phase
P.kd_swing_dn = P.kd_swing * [1; 1; 1];   % step down: swing damping per joint (hip, thigh, calf)
P.clear_dn = 0.06;       % m, step down: clearance above the start tread while moving
P.q3_dn_fast = -0.43;    % rad, step down, swings shorter than P.fast_T: straightest calf target (-0.43 = the joint limit)
P.k_q3_dn = 0;           % 1/s, same swings: calf speed target at most this times the angle left to P.q3_dn_fast (0 = off)
P.u_dn_fast = P.u_dn; P.u_xy_dn_fast = P.u_xy_dn; P.clear_dn_fast = P.clear_dn;   % step down, swings shorter than P.fast_T
P.kp_arm = 60;      P.kd_arm = 2;
P.tau_arm = st.tau_ff(13:18);
% Virtual model: body wrench from pose error (W), distributed on stance feet
P.Kp_pos = [1500; 1500; 5000];   P.Kd_pos = [300; 300; 500];
P.Kp_rot = [1000; 1000; 300];    P.Kd_rot = [80; 80; 30];
P.alpha = 1e-3;                  % force regularisation
P.mu = 0.4;                      % friction cone used for clipping (below set R min)
P.fz_max = 1200;                 % N per foot
P.dt = 0.002;                    % TS_CTRL
P.arm = armTaskParams();          % arm task-space command (fun task)
P.tpl.cmd = Simulink.Bus.createMATLABStruct('ActuatorCmdBus', [], [1 1], dd());
P.tpl.diag = Simulink.Bus.createMATLABStruct('ControlDiagBus', [], [1 1], dd());
end

function d = dd()
d = Simulink.data.dictionary.open('interfaces.sldd');
end

function m = robotMass()
rb = b2z1Tree('floating');
m = 0;
for k = 1:rb.NumBodies
    m = m + rb.Bodies{k}.Mass;
end
end