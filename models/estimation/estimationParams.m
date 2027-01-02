function E = estimationParams()
%ESTIMATIONPARAMS Parameters of the base state estimator (error-state EKF,
%   ekfStep.m). Design: "Base state estimator design (error-state EKF)"
%   (Claude Doc, 2026-12-17), sections Noise model and Measurement model.
p = defaultParams();
N = p.sensors.noise;
E.dt = 0.002;                                % TS_CTRL
E.g = p.g;
E.p_BI = [0; -0.02341; 0.04927];             % imu_link in base_link (URDF joint_imu), R_BI = I
E.r_foot = 0.032;                            % m, foot sphere radius (start height: feet on the ground)
% process noise (continuous densities), matched to the plant (sensorNoise.m)
E.acc_nd = 3 * N.acc_nd;                     % m/s^2/sqrt(Hz); 3x the sensor's density covers the
                                             % foot impacts and vibration (trot replay: NEES in band)
E.gyro_nd = N.gyro_nd;                       % rad/s/sqrt(Hz)
E.acc_rw = N.acc_rw;                         % m/s^2/sqrt(s)
E.gyro_rw = N.gyro_rw;                       % rad/s/sqrt(s)
E.foot_rw_stance = 0.003;                    % m/sqrt(s), foot random walk in contact (micro-slip)
E.foot_rw_light = 0.02;                      % m/sqrt(s), more for a foot without load, falling to 0 at E.f_full: a learned leg slid
E.f_full = 150;                              % N   3 cm under 60 to 130 N, taken for 5 deg of yaw (mission with controller L)
E.foot_rw_swing = 10;                        % m/sqrt(s), foot random walk in swing (forgotten)
% leg kinematics measurement
E.enc = max(N.enc, 1e-4);                    % rad, encoder angle sigma (floor keeps R > 0 without noise)
E.sig_s = 0.001;                             % m, kinematic model error (contact compliance, tolerances)
E.v_slip = 0.2;                              % m/s, horizontal foot speed in contact above this = sliding
E.gate = 200;                                % stance foot NIS above this = slip (re-anchor). Not the chi2(3)
                                             % 99.9 % bound (16.3): touchdown impacts reach NIS 50, and re-anchoring
                                             % on each let yaw follow the gyro bias (60 s replay: 8.5 deg vs 1.2 deg)
E.slip_var = 1e-3;                           % m^2, foot variance added when a slip is detected
% contact detection (foot force hysteresis)
E.f_on = 60;                                 % N
E.f_off = 30;                                % N
E.quiet_acc = 0.3;                           % m/s^2, start-up: | |f| - g | below this
E.quiet_gyro = 0.05;                         % rad/s
E.n_quiet = 25;                              % samples (50 ms) of quiet standing before init
E.n_loaded = 10;                             % else init level after 10 samples with four loaded feet
% initial covariance (sigma)
E.sig0 = struct('p', 1e-3, 'yaw', 1e-3, 'rp', 0.01, 'rp_level', deg2rad(2), 'v', 0.05, 'r', 0.01, ...
    'ba', N.acc_b0, 'bg', N.gyro_b0);
% cup observer (cupStep.m): first slosh mode from the cup geometry and fill
E.cup.R = p.cup.inner_diameter / 2;          % m
E.cup.freeboard = p.cup.freeboard;           % m
k1 = 1.841;                                  % first cylindrical-tank mode
E.cup.wn = sqrt(p.g * k1 / E.cup.R * tanh(k1 * p.cup.water_height / E.cup.R));   % rad/s, ~21.2
E.cup.zeta = 0.02;                           % ASSUMED, same nominal value as the plant (0.01 to 0.05)
% cup in the hand, from the arm torques (heldCup.m). Replay of the missions: 0.03 to 0.05 kg with an empty
% hand at rest (up to 0.15 walking), 0.42 to 0.61 kg with the cup (at least 0.16 walking)
E.held = struct('com', p.robot.tcp_offset(:) + [0; 0; p.cup.height / 2 - 0.03], 'closed', p.cup.grip_closed, ...
    'tau', 0.5, 'm_on', 0.25, 'm_off', 0.12, 'den_min', 1, ...   % com m (as armTaskParams C.pay_com), tau s, m_* kg
    'pad', [0.13 0.32], 'pad_off', 0.08, 'tau_v', 0.1, 'v_still', 0.03, 't_closed', 1.0, 't_still', 0.3);   % kg, m/s, s: paddle. Final missions, after the lift: 0.16 to 0.28 with it, at most 0.09 without
E.fix_n = 500;                               % steps (1 s) over which a correction at the table is spread (poseFix)
% outputs
W = controlWParams();
E.com_B = W.com_B;                           % m, CoM in the base frame, stand posture
dd = Simulink.data.dictionary.open('interfaces.sldd');
E.tpl.est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
E.tpl.cup = Simulink.Bus.createMATLABStruct('CupStateBus', [], [1 1], dd);
end