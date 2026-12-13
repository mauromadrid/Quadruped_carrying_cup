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
A.kp = [150 150 150 60 40 40];            % N m/rad
A.kd = [8 8 8 3 1.5 1.5];                 % N m s/rad (about 0.6 of critical with the link and rotor inertia)
A.q_min = [-2.6; 0; -2.88; -1.52; -1.34; -2.79];
A.q_max = [2.6; 2.96; 0; 1.52; 1.34; 2.79];
A.rotor = 0.01 * ones(6, 1);              % kg m^2, Z1 rotor inertia at the joint (motor model, plantParams)
A.b_visc = 0.5 * ones(6, 1);              % N m s/rad, joint damping (motor model)
A.tau_coul = 0.3 * ones(6, 1);            % N m, joint Coulomb friction (motor model)
A.pay_mass = p.paddle.mass;
A.pay_com = p.robot.tcp_offset(:) + p.paddle.com(:);   % paddle centre, gripperStator frame
end
