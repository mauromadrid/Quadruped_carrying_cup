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
P.stance_meas = true;              % the force QP moves the body; with the reference pose the body lag (9 cm on stairs) became 25 N pushing
                                   % the feet backwards, outside the friction limit
P.td_wait = 0.2;                   % push only with feet on the ground: late feet were pushed down and back in the air and slid 5 to 12 cm
P.td_prob = 0.2;                   % 36 N: a late foot that stood with 40 to 50 N never got the contact flag (60 N) and carried nothing for 60 ms
P.v_back = 0.5;                    % m/s, late feet past their foothold come back to it while they lower: 3 to 7 cm past it they stepped off the side of the stairs
P.td_high = 0.015;                 % a trotting foot that met a 5 cm board pushed on to its target below it: body up 4 cm, water spilled
P.td_lost = 0.01;                  % a foot that only brushed a board hung in the air, then slammed down (15 rad/s, 1300 to 3200 N)
P.lim.on = true;                   % explicit joint speed and angle limits for legs without ground contact (legLimit)
P.keep_wrench = true;              % the standing feet take over the planned force of a foot that has just lifted (controlDStep)
P.load_rate = 5000;              % crawl: load in and out of a foot over about 40 ms; it jumped (calf 0 to 63 N m in one step)
P.u_up = 0.60;                     % step up: lift over a longer part of the swing than D (0.45): the calf reached 101 % of its
                                   % speed limit (S17, seed 12); the foot still passes the edge 6 cm above it
% Trot step-ups (0.25 s swings), from an offline search over 140 step-up swings of 6 saved S17 trot
% runs replayed through the leg kinematics with their real body motion (tools/swingopt): planned knee peak
% 15.4 -> 13.8 rad/s, swings planned above 75 % of a joint limit 53 -> 6, no swing closer to a stair edge,
% and the foot stays above the tread until its forward move ends, as before. (Apex 6 cm and the move
% ending at 88 % planned 12.6 rad/s but landed feet 0 to 1.6 cm from the nosing or against the riser.)
P.fast_T = 0.27;                   % s, swings shorter than this use the fast shape: the trot's 0.25 s, not the crawl's 0.28 s
                                   % (at 0.35 the crawl took it and a foot landed 0.7 cm from a riser, tStairsW)
P.u_up_fast = 0.75;                % rise over 75 % of the swing (was 0.60)
P.u_xy_up_fast = [0.35 0.85];      % move forward from 35 to 85 % (was 30 to 85)
P.apex_up_fast = 0.12;             % m, bell height on top of the rise at most (the planner asks for 8 cm, 12 cm onto the first step)
P.u_dn = 0.42;                     % step down: start lowering earlier than D (0.5), for a gentler drop; the foot
                                   % is still above the start tread when the horizontal motion ends (P.u_xy_dn)
% Step down, gentler than D: with the forward move in half the swing the thigh
% overshot, the foot went 4 to 6 cm too far and the hip swung it down at 3 m/s,
% which rolled the body and tilted the cup.
% Trot step-downs, from an offline search over 720 shapes on the 384 step-down swings of 16 saved S17 trot
% descents: planned knee peak 14.8 -> 11.5 rad/s, no swing closer to a stair edge (the knee peaked at 75 % of
% the swing, dropping the foot in its last half; starting earlier spreads the drop)
P.u_dn_fast = 0.30;                % start lowering at 30 % (the crawl's 42)
P.u_xy_dn_fast = [0.05 0.70];      % forward move from 5 to 70 %
P.clear_dn_fast = 0.045;           % m, clearance above the start tread (the crawl's 6 cm)
% The foot is low while the body is still behind, so the calf target reached its limit and the speed
% target kept pushing: calf stop hits just before landing (S17 trot down, seeds 18, 19, 22, 26)
P.q3_dn_fast = -0.55;              % rad, 0.12 short of the limit (the leg is 1 cm shorter)
P.k_q3_dn = 30;                    % 1/s, slow the calf down on the way there
P.u_lift_dn = 0.3;                 % slower lift
P.u_xy_dn = [0.1 0.7];             % longer forward move
P.kd_swing_dn = [5; 10; 10];       % more damping at thigh and calf
[m, I_B, comB] = srbdInertia();
M.n = 10;                          % horizon steps used (<= N_MPC)
M.dt = 0.03;                       % s, = DT_MPC (planner's x_ref spacing)
M.lead = 1;                        % the plan is 20 ms old and the MPC's answer comes 10 ms later: use it one 30 ms step ahead
M.blk = [1 1 2 2 2 2];             % steps over which each block of forces is held (move blocking; sum = M.n)
M.n_ia = 5 * 4 * numel(M.blk);     % constraints (warm start size)
M.m = m;
M.I_B = I_B;                       % kg m^2, about the CoM, body axes, stand posture
M.g = 9.81;
M.mu = 0.4;
M.k_arm = 1;                       % share of the torque that comes from the body moving over its feet (0 = left out)
M.fz_max = 900;                    % N per foot
% weights on [rpy; p; omega; v] (Di Carlo 2018 style, scaled to 80 kg)
M.Q = [120; 40; 10; 20; 60; 80; 1; 1; 0.5; 2; 2; 1];   % roll and lateral raised for the crawl (S17 rolled 12 deg)
M.tube_t = 50;                     % N per foot, reserve to the friction limit for later corrections (0 = off)
M.tube_z = 120;                     % N per foot, the same to fz_max
M.tube_grow = [0 0.4 0.7 1 1 1];   % share of it per block of M.blk
M.f_ref = 1;                       % share of the weight the force cost counts from (0 = from zero force)
M.R = 1e-5;
M.max_iter = 200;
% Leg length limit of the standing feet (srbdMpc): pushed on the stairs the body moved away from a foot until its knee
% was straight, 0.01 rad past the stop (S17, 5 of 17 flights)
M.w_leg = 2000;                    % penalty on the square of the excess length, in m^2 (0 = off); height has 80
M.leg_max = sqrt(0.11973^2 + 0.35^2 * (2 + 2 * cos(0.55)));    % m, hip joint to foot with the knee 0.12 rad before its stop
P.mpc = M;
P.leg_max = M.leg_max;                    % m, the same length limit for the pose PD (controlDStep)
P.k_leg = 8000;                    % N/m of excess length
P.t_leg = 0.1;                     % s, excess expected this far ahead at the present speed
P.f_leg = 400;                     % N per leg at most
P.com_B = comB;                    % m, CoM in the base frame (stand posture)
% Pose PD added to the MPC wrench. It includes the pull the stance joint springs
% had on the body (four feet on S17: 850 to 1650 N/m horizontal, 2100 to 3700
% vertical, 190 to 590 N m/rad) before P.stance_meas took it away: here it stays
% inside the friction cones. Without it the body trailed 18 cm on the stairs.
% Trot on the flat: horizontal damping 180 was a quarter of critical, the flat trot swayed at 0.85 Hz (side) and
% 1.2 Hz (along), more every second (0.05 to 0.2 m/s in 10 s on the EKF); with the 2 Hz steps
% that shook the cup at 3 Hz, the water's own frequency, and it spilled.
% The crawl keeps 180: with 360 its body followed the stop and go of the steps harder, and the cup
% climb with pushes spilled on seeds that had passed (margins 0.05 and 0.03 to -0.06 and -0.02).
Q.Kp_pos = [1500; 1500; 3300]; Q.Kd_pos = [180; 180; 330]; Q.Kd_pos_trot = [360; 360; 330];
Q.t_pause = 0.02;                    % s, trot damping only if the pause on four feet is shorter, so not with stairs in sight:
                                     % there it put a foot 2 cm from a nosing (S17 up, EKF seed 12)
Q.Kp_rot = [550; 850; 250];    Q.Kd_rot = [50; 70; 25];
Q.w_wrench = [1; 1; 1; 10; 10; 10];  % wrench tracking weights [F; tau]
Q.w_mpc = 1e-3;                      % pull toward the MPC forces
Q.w_reg = 1e-6;
Q.w_df = 0.02;                       % penalty on the change of each foot force since the last step (Mauro): the load
                                     % moves between the feet over about dt * w_df / w_mpc = 40 ms; the body wrench is
                                     % weighted 50 times higher, so corrections of the body are not slowed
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
