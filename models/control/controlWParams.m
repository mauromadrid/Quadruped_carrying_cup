function P = controlWParams()
%CONTROLWPARAMS Parameters of controller W (SRBD MPC + whole-body force QP).
%   W keeps D's leg machinery (swing trajectories, stance anchors, joint PD,
%   J' f torques; controlDParams) and replaces D's force distribution:
%   - P.mpc: single-rigid-body MPC at TS_MPC planning the foot forces over
%     the horizon (srbdMpc.m)
%   - P.qp:  force QP at TS_CTRL tracking the MPC forces and a pose PD
%     wrench, with friction cones, normal force and joint torque limits
%     (forceQp.m)
P = controlDParams();
P.u_dn = 0.42;                     % step down: start lowering earlier than D (0.5), for a gentler drop; the foot
                                   % is still above the start tread when the horizontal motion ends (P.u_xy_dn)
% Step down, gentler than D: with the forward move in half the swing the thigh
% overshot, the foot went 4 to 6 cm too far and the hip swung it down at 3 m/s,
% which rolled the body and tilted the cup.
P.u_lift_dn = 0.3;                 % slower lift
P.u_xy_dn = [0.1 0.7];             % longer forward move
P.kd_swing_dn = [5; 10; 10];       % more damping at thigh and calf
[m, I_B, comB] = srbdInertia();
M.n = 10;                          % horizon steps used (<= N_MPC)
M.dt = 0.03;                       % s, = DT_MPC (planner's x_ref spacing)
M.blk = 2;                         % forces held over this many steps (move blocking)
M.n_ia = 5 * 4 * M.n / M.blk;      % constraints (warm start size)
M.m = m;
M.I_B = I_B;                       % kg m^2, about the CoM, body axes, stand posture
M.g = 9.81;
M.mu = 0.4;
M.fz_max = 900;                    % N per foot
% weights on [rpy; p; omega; v] (Di Carlo 2018 style, scaled to 80 kg)
M.Q = [120; 40; 10; 20; 60; 80; 1; 1; 0.5; 2; 2; 1];   % roll and lateral raised for the crawl (S17 rolled 12 deg)
M.R = 1e-5;
M.R_swing = 1;                      % penalty holding swinging feet's forces at ~0
M.max_iter = 200;
P.mpc = M;
P.com_B = comB;                    % m, CoM in the base frame (stand posture)
Q.Kp_pos = [300; 300; 800];   Q.Kd_pos = [80; 80; 120];   % pose PD added to the MPC wrench
Q.Kp_rot = [300; 300; 100];   Q.Kd_rot = [30; 30; 15];
Q.w_wrench = [1; 1; 1; 10; 10; 10];  % wrench tracking weights [F; tau]
Q.w_mpc = 1e-3;                      % pull toward the MPC forces
Q.w_reg = 1e-6;
Q.mu = 0.4;
Q.fz_max = 1200;
Q.tau_max = [200; 200; 320];          % N m per leg joint (hip, thigh, calf)
Q.tau_margin = 0.9;                   % use at most this share of it (STR-07)
Q.max_iter = 50;
P.qp = Q;
end

function [m, I, comB] = srbdInertia()
% Composite mass, CoM and inertia about the CoM (base axes) at the stand pose.
rb = b2z1Tree('floating');
[~, idx] = b2z1JointMap(rb);
p = defaultParams();
q = homeConfiguration(rb);
q(1:7) = [1 0 0 0 0 0 0]';
q(idx) = p.robot.q_stand(:);
m = 0; c = zeros(3, 1);
T = cell(rb.NumBodies, 1);
for k = 1:rb.NumBodies
    b = rb.Bodies{k};
    T{k} = getTransform(rb, q, b.Name);
    m = m + b.Mass;
    c = c + b.Mass * (T{k}(1:3, 1:3) * b.CenterOfMass(:) + T{k}(1:3, 4));
end
comB = c / m;
I = zeros(3);
for k = 1:rb.NumBodies
    b = rb.Bodies{k};
    in = b.Inertia;                 % [Ixx Iyy Izz Iyz Ixz Ixy] about the body frame origin
    Io = [in(1) in(6) in(5); in(6) in(2) in(4); in(5) in(4) in(3)];
    R = T{k}(1:3, 1:3); o = T{k}(1:3, 4);
    cB = R * b.CenterOfMass(:);
    Sc = [0 -cB(3) cB(2); cB(3) 0 -cB(1); -cB(2) cB(1) 0];
    Ic = R * Io * R' + b.Mass * (Sc * Sc);          % about the body's own CoM
    rc = o + cB - comB;
    Sr = [0 -rc(3) rc(2); rc(3) 0 -rc(1); -rc(2) rc(1) 0];
    I = I + Ic - b.Mass * (Sr * Sr);
end
I = (I + I') / 2;
end
