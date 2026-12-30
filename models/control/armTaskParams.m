function A = armTaskParams()
%ARMTASKPARAMS Arm task-space command (armTask.m) for the fun task, shared
%   by controllers D and W (P.arm).
p = defaultParams();
A.tcp = p.robot.tcp_offset(:);
A.offset = p.paddle.offset(:);           % blade centre in the TCP frame
A.tcp_home = [0.55 0 0.42];               % TCP home in the yaw-aligned base frame (keep-up)
A.t_deploy = 1.0;                         % s, from the posture to the home pose
A.t_return = 0.25;                        % s, back home after a hit
A.t_latch = 0.08;                         % s, hit latched this long before it
A.tau_n = 0.03;                           % s, blade normal lag
A.k_hold = 0.05;
A.ik_iter = 2;
A.dq_max = 0.02;                          % rad per step (10 rad/s): larger IK steps are cut to this
A.grasp_dq = 0.004;                       % rad per step (2 rad/s): the same for GRASP until the gripper closes, reached over
A.fold_dq = 0.002;                        % rad per step (1 rad/s): folding the arm after a pick-up without the cup
A.grasp_tau = 0.04;                       % s, smoothing of the joint speed command (GRASP, empty hand)
A.grasp_ramp = 0.4;                       % s from its start: the folded arm set off at full speed (joint 1 torque step 25 % of its limit)
A.kp = [150 150 150 60 40 40];            % N m/rad
A.kd = [8 8 8 3 1.5 1.5];                 % N m s/rad (about 0.6 of critical with the link and rotor inertia)
A.q_min = [-2.6; 0; -2.88; -1.52; -1.34; -2.79];
A.q_max = [2.6; 2.96; 0; 1.52; 1.34; 2.79];
A.rotor = 0.01 * ones(6, 1);              % kg m^2, Z1 rotor inertia at the joint (motor model, plantParams)
A.b_visc = 0.5 * ones(6, 1);              % N m s/rad, joint damping (motor model)
A.tau_coul = 0.3 * ones(6, 1);            % N m, joint Coulomb friction (motor model)
A.pay_mass = p.paddle.mass;
A.pay_com = p.robot.tcp_offset(:) + p.paddle.com(:);   % paddle centre, gripperStator frame
% STRIKE with free hand rotation (table tennis returns, swingRef)
A.swing = struct('q_ready', [0.94; 1.98; -1.58; 0.42; 0.17; 0.54], 't_lead', 0.004, 't_back', 0.7, 't_latch', 0.04, 't_body', 0.15, 'v_lim', 3.4, 'u_lim', 1.0, 'tau_max', [30; 60; 30; 30; 30; 30], ...
    'b_visc', [1.5; 2.5; 1.5; 1.5; 1.5; 1.5], ...  % N m s/rad, all of the joints' damping: motor model 0.5 and the 1 (shoulder 2) of the Z1's URDF, which Simscape adds; without it the hits were up to 30 % too slow upward
    't_min', 0.12, 'ik_iter', 20, ...
    'kp', [250 250 250 80 50 50], 'kd', [24 24 24 7 3.4 3.4]);   % carry gains: with A.kp the joints trailed by 8 to 16 ms and hit 13 % too slow
    % rad; s: command this far ahead of the plan (delay of the loop), back to ready after a hit, plan kept before it, shortest swing taken; body motion carried on for at most t_body s; joint speed (rad/s) a late change of the hit may ask for
% CARRY_CUP (armCarry)
C.home = [0.60; 0; 0.50];                 % m, cup carry position from the base, turned with the reference heading
                                          % and C.k_pitch of the reference pitch: from a scan over body pitch +-33 deg,
C.k_pitch = 0.5;                          % at least 28 deg to every joint stop, wrist 0.19 m from the joint 1 axis
C.kp = [250; 250; 250; 80; 50; 50];       % N m/rad
C.kd = [24; 24; 24; 7; 3.4; 3.4];         % N m s/rad (twice this passed on more of the body's motion before
                                          % each landing on the descent: 36 instead of 22 deg)
C.g_soft = 1;                             % share of kp and kd around a planned landing,
C.t_pre = 0.01; C.t_post = 0.06; C.t_ramp = 0.04;   % s, from t_pre before to t_post after it, then back up in t_ramp
C.tau_hold = 0.01;                        % s, filter on the joint PD torque that is held while the PD is loose (0 = off)
C.k_dyn = 0;                              % 0..1, feedforward of the base's acceleration (armCarry)
C.t_blend = 0.02;                         % s, blending time of a new 50 Hz reference sample
C.w_coul = 0.2;                           % rad/s, the friction feedforward reverses over this speed: at 0.05 its
                                          % sudden sign changes showed up as cup jolts
C.tau_base = 0.3;                         % s, base pose for the arm: velocity and gyro integrated, pulled to the
                                          % estimate this slowly (0 = estimate as it is), see armCarry
C.zeta_w = 0.6;                           % damping ratio the hand adds to the water's swing (0 = off, the water's own is 0.02): replays of 6 trots
                                          % over the boards, worst spill margin 0.09 without, 0.85 with it, 0.74 with C.wn_w 15 % wrong
C.wn_w = 21.1;                            % rad/s, the water's first mode (3.4 Hz, estimationParams E.cup.wn)
C.w_wash = 5;                             % rad/s, the hand goes back to its path this fast
C.a_wmax = 4;                             % m/s^2, largest damping acceleration (9 mm at 3.4 Hz)
C.l_wrist = 0.0492 + 0.051;               % m, joint 5 to gripperStator along the hand
C.r_sing = 0.15; C.d_sing = 0.05;         % m, extra IK damping of joints 1 and 5 near the joint 1 axis
C.qd_max = 3;                             % rad/s, target joint speed limit (Z1 joints: pi)
C.tau_f = 0.004;                          % s, filter on the acceleration feedforward
C.t_hold = 0.04;                          % s, longest extrapolation of the 50 Hz reference
C.pay_mass = p.cup.mass_water + p.cup.mass_cup;
C.pay_com = p.robot.tcp_offset(:) + [0; 0; p.cup.height / 2 - 0.03];   % as plantParams P.cup.com
A.carry = C;
% GRASP (pick-up): gripper opening before the close phase, and below which it holds the cup
A.grasp_seed = [-1; 1; -1; 0; 0; 0];      % rad, GRASP inverse-kinematics start (reaches the pedestal side, reachCheck)
A.grasp_q_min = A.q_min; A.grasp_q_min(1) = -2.0;   % rad, GRASP joint range: base joint turned to the right (pedestal side),
A.grasp_q_max = A.q_max; A.grasp_q_max(1) = 0.3;    % else the IK can wander into the branch facing back (seed 1)
A.grip_open = 0.8;                        % rad (gripper_cmd)
A.grip_closed = p.cup.grip_closed;
end
