function P = plantParams(env)
%PLANTPARAMS Parameters of the Simscape plant (b2z1_plant.slx), loaded into
%   its model workspace as P. Joint vectors have 19 entries: the 18 contract
%   joints (FR, FL, RR, RL legs as hip/thigh/calf, then Z1 joint1..joint6;
%   see tools/plant/b2z1JointMap.m) followed by the gripper.
%
%   Sources (NFR-01):
%   - inertials, joint limits, torque and speed limits: robot/b2z1.urdf
%     (unitree_ros b2_description / z1_description, commit 9f64f728);
%   - leg armature 0.1 kg m^2 and joint damping 1 N m s/rad: Unitree's own B2
%     MuJoCo model (unitree_mujoco unitree_robots/b2/b2.xml, commit 1eb6642e);
%   - Z1 armature, friction, knee of the torque-speed curve: ASSUMED, marked.
%
%   P is compiled into the plant. P.env and P.cup.held are only defaults:
%   environment and cup are set per run by the model argument RT (plantRun.m).
arguments
    env (1,:) char = 'FLAT'    % FLAT | S17 | S20 | MISSION
end
p = defaultParams();
P.mount = p.robot.arm_mount_xyz;
P.g = p.g;

% Initial state: joints at the stand pose, feet just touching flat ground.
P.q0 = [p.robot.q_stand(:); 0];
P.r_foot = 0.032;                                  % URDF foot collision sphere
P.foot_z_stand = 0.512;                            % base_link to foot centre at q_stand (b2z1Tree FK)
P.h0 = P.foot_z_stand + P.r_foot + 0.002;          % m, base height at t = 0

% Motor model, per joint: tau = sat_ts(tau_cmd) - friction
leg.tau_max = [200 200 320];                       % N m, URDF effort (MuJoCo ctrlrange 200/200/300)
leg.w_max = [23 23 14];                            % rad/s, URDF velocity
arm.tau_max = [30 60 30 30 30 30];                 % N m, z1.urdf effort
arm.w_max = pi * ones(1, 6);                       % rad/s, z1.urdf velocity
P.motor.tau_max = [repmat(leg.tau_max, 1, 4), arm.tau_max, 30]';
P.motor.w_max = [repmat(leg.w_max, 1, 4), arm.w_max, pi]';
P.motor.knee = 0.6;                                % ASSUMED: full torque up to 0.6*w_max, then linear to 0 at 1.2*w_max
P.motor.w_zero = 1.2;
P.motor.armature = [0.1 * ones(12, 1); 0.01 * ones(6, 1); 0.001];   % kg m^2 (arm, gripper ASSUMED)
P.motor.b_visc = [ones(12, 1); 0.5 * ones(6, 1); 0.1];              % N m s/rad (arm, gripper ASSUMED)
P.motor.tau_coul = [0.5 * ones(12, 1); 0.3 * ones(6, 1); 0.1];      % N m, ASSUMED Coulomb friction
P.motor.w_coul = 0.02;                             % rad/s, tanh smoothing of Coulomb friction
P.motor.armature_net = [false(18, 1); true];       % build-time, per joint: armature through a rotational network (2 extra states each; legs off for speed, see decisions.md)
P.motor.armature_body = true;                      % build-time: joints without the network get a stateless inertia on the follower frame
P.motor.tau_filter = 0;                            % s, first-order filter on the torque inputs (Simulink-PS); the network version had it implicitly

% Safe stop (ActuatorCmdBus.damping_mode)
P.kd_safe = [5 * ones(12, 1); 1 * ones(6, 1)];

% Gripper: position PD on gripper_cmd (0 = closed), effort limited by gripper_force_max
P.gripper.kp = 20; P.gripper.kd = 0.5;

% Contact (sphere-box): penalty model
P.contact.k = 1e5;                                 % N/m
P.contact.d = 1e3;                                 % N s/m
P.contact.w = 1e-4;                                % m, transition region
P.contact.v_crit = 1e-2;                           % m/s
P.limit.k = 1e4;                                   % N m/rad, joint hard-stop stiffness (bounds from the URDF)
P.limit.d = 10;                                    % N m s/rad, hard-stop damping
P.limit.w = 1e-2;                                  % rad, hard-stop transition region
P.local_solver = false;                            % fixed-step local solver for the mechanics (buildPlant)
P.local_ts = 2.5e-4;                               % s, its step (rate transitions to the 1 kHz sensors)
P.env_n_max = 6;                                   % build-time: stair bricks in the model
P.env = envGeometry(env, P.env_n_max);             % contact bricks (floor + stairs), W

P.tcp_offset = p.robot.tcp_offset(:);              % m, TCP in gripperStator frame
% Lidars (plantLidarFrames): mounts, L2 scan model, bus template
P.arm_mount = p.robot.arm_mount_xyz(:);
P.lid_f = p.sensors.lid_f;
P.lid_r = p.sensors.lid_r;
P.l2 = p.sensors.l2;
P.tpl.lidar = Simulink.Bus.createMATLABStruct('LidarFrameBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));

% Cup (requirements 1.4): rigid cup + water on the TCP, axis along the
% gripperStator z axis; first-mode slosh pendulum (plantSlosh.m).
P.cup.held = false;                                % per run: plantRun(env, held) adds 0.5 kg at the TCP
P.cup.R = p.cup.inner_diameter / 2;
P.cup.freeboard = p.cup.freeboard;
P.cup.mass = p.cup.mass_water + p.cup.mass_cup;
P.cup.h_water = p.cup.water_height;
k = 1.841;
P.cup.wn = sqrt(p.g * k / P.cup.R * tanh(k * P.cup.h_water / P.cup.R));   % rad/s, ~21.2 (3.4 Hz)
P.cup.zeta = 0.02;                                 % ASSUMED, requirements give 0.01 to 0.05
P.cup.com = [0; 0; p.cup.height / 2 - 0.03];       % m, cup frame (origin at the grip point), ASSUMED
P.cup.moi = P.cup.mass * [(3 * P.cup.R^2 + p.cup.height^2) / 12 * [1 1], P.cup.R^2 / 2];   % solid-cylinder approx.

% Fun task: ball (plantBall.m, analytic, TS_CTRL), paddle held in the gripper
% (mass through the TCP payload, plantRun), body stereo ball detections
% (plantBallDetect.m, TS_BALL).
P.ball = p.ball;
P.paddle = p.paddle;
P.table = p.table;
P.ready = struct('xy', 0.15, 'yaw', deg2rad(10), 'v', 0.05, 't', 3.0);   % launcherReady: robot at the table (mission)
P.stereo = p.sensors.stereo;
P.dt_ctrl = 0.002;                                 % TS_CTRL
% Proprioceptive sensor noise (sensorNoise.m); on and seed are per run (RT)
P.noise = p.sensors.noise;
P.noise_on = false;
P.noise_seed = 0;
P.dt_ball = 0.01;                                  % TS_BALL
P.paddle_held = false;                             % per run (plantRun fun.paddle)
% Pick-up (CUP-08, plantCupObject.m): per run (plantRun pick, pedestal pose)
P.pick = false;
P.ped = p.pedestal.pose;
P.pick_mass = P.cup.mass;
P.pedestal = p.pedestal;
P.cup.outer_radius = p.cup.outer_radius;
P.cup.height = p.cup.height;
P.cup.grip_height = p.cup.grip_height;
P.cup.grip_tol = p.cup.grip_tol;
P.cup.grip_ang = p.cup.grip_ang;
P.cup.grip_closed = p.cup.grip_closed;
P.pad_stand = p.paddle.stand; P.pad_tol = p.paddle.grip_tol;     % paddle on its stand (plantPaddleObject)
P.pad_slip = 0;                                    % per run (plantRun fun.slip)
P.cup.grip_open = p.cup.grip_open; P.cup.place_drop = p.cup.place_drop; P.cup.place_in = p.cup.place_in; P.cup.place_ang = p.cup.place_ang;
P.cup.w_acc = 2 * pi * 30;                         % rad/s, low-pass on the hand acceleration in the cup's inertial force
P.wrist = p.sensors.wrist;
P.dt_cam = 0.03;                                   % TS_CAM
P.trunk_box = [0.5 0.28 0.15];                     % m, URDF base_link collision box

% Bus templates used by the sensor and ground-truth blocks
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.sensor0 = Simulink.Bus.createMATLABStruct('SensorBus', [], [1 1], dd);
P.gt0 = Simulink.Bus.createMATLABStruct('GroundTruthBus', [], [1 1], dd);
P.det0 = Simulink.Bus.createMATLABStruct('BallDetectionBus', [], [1 1], dd);
P.wd0 = Simulink.Bus.createMATLABStruct('WristDepthBus', [], [1 1], dd);
end
