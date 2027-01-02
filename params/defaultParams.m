function params = defaultParams()
%DEFAULTPARAMS Physical and test parameters shared by models, tests and +metrics.
%   Values marked PLACEHOLDER are set properly by their owner agent (mostly
%   the Plant agent at G1 from the B2/Z1 URDF). Requirement numbers refer to
%   docs/design/requirements-and-metrics.md.

params.g = 9.81;                               % m/s^2, gravity magnitude (W z up)

% Robot (Plant agent fills from the URDF at G1)
params.robot.q_stand = [repmat([0 0.8 -1.5], 1, 4), zeros(1, 6)]';  % PLACEHOLDER rad, legs + arm
params.robot.base_height_stand = 0.55;         % PLACEHOLDER m, nominal standing height
params.robot.T_gripper_tcp = eye(4);           % PLACEHOLDER
params.robot.tcp_offset = [0.13 0 0];          % m, TCP in gripperStator frame, between the jaws (to check vs CAD)
params.robot.arm_mount_xyz = [0.05 0 0.088];   % m, on the trunk top plate, behind the B2 lidar tower (x 0.27 to 0.42 in the mesh)
params.robot.urdf = 'b2z1.urdf';               % robot/b2z1.urdf, from tools/plant/composeB2Z1Urdf.m

% Lidars (decision log 2026-12-06: two hemispherical L2-class lidars on the
% front and rear faces, tilted down). Sensor frame z = dome axis; the axis
% points forward (rear: backward) and pitch_down below the horizon.
params.sensors.lid_f = struct('xyz', [0.43 0 0.05], 'yaw', 0, 'pitch_down', deg2rad(25));
params.sensors.lid_r = struct('xyz', [-0.41 0 0.05], 'yaw', pi, 'pitch_down', deg2rad(25));
params.sensors.l2 = struct('fov_pol', deg2rad(96), ...  % dome half-angle from the axis (360 x 96 deg)
    'n_az', 160, 'n_pol', 40, ...                       % 6400 points per 10 Hz frame (L2: 64 kpts/s)
    'r_min', 0.05, 'r_max', 30, 'nmax', 8192, ...
    'mass', 0.230, 'size', [0.075 0.075 0.065], ...     % kg, m, each lidar (L2 datasheet)
    'sigma', 0.01);                                     % m, range noise (L2 accuracy +-2 cm; sigma assumed)          % blind zone, range, LIDAR_NMAX

% Body stereo camera (contracts 2.1, fun-task-options): front face above the
% front lidar, pitched up so that both a ball over the paddle and one coming
% over the table stay in view (field of view: OAK-D Pro W, OV9282 pair). Optical
% frame: z forward along the axis, x right, y down. Ball detections: 3-D
% Gaussian noise sigma0 + sigma_r * range^2, dropouts, latency 30-60 ms
% (set N: 45 ms); the detection carries its capture time in t.
params.sensors.stereo = struct('xyz', [0.40 0 0.24], 'pitch_up', deg2rad(28), ...
    'hfov', deg2rad(127), 'vfov', deg2rad(80), 'r_max', 6, ...
    'ball_sigma0', 0.002, 'ball_sigma_r', 0.003, 'ball_dropout', 0.05, 'ball_latency', 0.045);

% Wrist depth camera (CUP-08 pick-up): on the gripper, looking along the
% hand (TCP x). Pose in the TCP frame; optical frame z along TCP x, x = -TCP y,
% y = -TCP z. Depth noise sigma0 + sigma_r * depth (per pixel), no latency
% modelled beyond the frame period TS_CAM. Values ASSUMED (a small RGB-D
% module such as the Z1's optional wrist camera).
params.sensors.wrist = struct('xyz', [-0.06 0 0.06], 'hfov', deg2rad(70), 'vfov', deg2rad(55), ...
    'r_min', 0.07, 'r_max', 2.0, 'sigma0', 0.002, 'sigma_r', 0.005);

% Proprioceptive sensor noise (set R, cfg.noise; estimator design doc,
% Noise model). Body and cup IMU: Bosch BMI088 as a stand-in for the B2's
% unpublished IMU (flyer: accel 230 ug/sqrt(Hz), gyro 0.014 deg/s/sqrt(Hz));
% bias random walks, turn-on biases, encoder and foot-force noise ASSUMED.
params.sensors.noise = struct( ...
    'acc_nd', 230e-6 * 9.80665, ...      % m/s^2/sqrt(Hz), accelerometer white noise density
    'gyro_nd', deg2rad(0.014), ...       % rad/s/sqrt(Hz), gyro white noise density
    'acc_rw', 1e-3, ...                  % m/s^2/sqrt(s), accelerometer bias random walk (ASSUMED)
    'gyro_rw', 1e-5, ...                 % rad/s/sqrt(s), gyro bias random walk (ASSUMED)
    'acc_b0', 0.05, ...                  % m/s^2, turn-on accelerometer bias, 1 sigma (ASSUMED)
    'gyro_b0', 5e-3, ...                 % rad/s, turn-on gyro bias, 1 sigma (ASSUMED)
    'enc', 1e-3, ...                     % rad, joint encoder angle (ASSUMED)
    'enc_vel', 0.02, ...                 % rad/s, joint velocity (ASSUMED)
    'force', 5);                         % N, foot force (ASSUMED)

% Fun task: table-tennis ball and paddle (requirements 1.6, contracts 5.3).
% Ball: point mass, quadratic drag kd = rho Cd A / (2 m), no spin. Paddle:
% held in the gripper (welded), blade centre at offset in the TCP frame,
% blade normal = TCP z. Impact: normal restitution e, tangential velocity
% (relative to the blade) scaled by e_t.
params.ball = struct('r', 0.02, 'm', 0.0027, 'kd', 0.13, 'e', 0.85, 'e_t', 0.9, ...
    'spin_on', 1, 'km', 0.0036, 'mu', 0.6, 'grip', 0.6, 'net_on', 1, 'net', paddleNetParams());   % spin_on 1: Magnus force km (w x v) and bounces with friction mu and grip (ballBounceSpin); 0: e_t (docs/design/table-tennis-spin.md)
params.paddle = struct('offset', [0.12 0 0], 'radius', 0.075, 'mass', 0.15, ...
    'com', [0.10 0 0], 'moi', [2e-4 6e-4 7e-4]);

% Fun task L2: table (near edge at x0, centre line at y0, W; top h above the
% ground), net across its middle, launcher nozzle over the far half. Table
% bounce: normal restitution e (ITTF: 30 cm drop, 23 cm back), tangential
% factor e_t ASSUMED (no spin). The launcher sends each ball through
% [y; z] = aim_yz + ScenarioBus.launch_aim at x = x0 + aim_x, after one bounce.
params.table = struct('len', 2.74, 'width', 1.525, 'h', 0.76, 'thick', 0.03, 'net', 0.1525, ...
    'x0', 1.25, 'y0', 0.45, 'e', 0.87, 'e_t', 0.75, 'mu', 0.25, 'grip', 0.4, ...
    'frame', [-0.4 0 pi]);               % [x y yaw] W of the play frame x0 and y0 are given in (playFrame): where the robot stands to play, its back to the stairs
params.launcher = struct('p', [2.24 0 0.40], 'aim_x', -0.25, 'aim_yz', [0 0.95]);   % nozzle [x y z] from the near edge centre, top

% Cup (requirements 1.4)
params.cup.inner_diameter = 0.08;              % m
params.cup.height = 0.10;                      % m
params.cup.water_height = 0.08;                % m
params.cup.freeboard = 0.02;                   % m (spill when wall rise >= freeboard)
params.cup.outer_radius = 0.045;               % m
params.cup.grip_height = 0.03;                 % m, grip point (cup frame origin) above the cup bottom
% Pick-up (CUP-08): the cup stands on a pedestal beside the stairs approach;
% grasped, then welded (latch: TCP within grip_tol of the grip point, hand
% upright within grip_ang, gripper closed below grip_closed).
params.pedestal = struct('pose', [0.55 -0.50 0.69 0], 'size', [0.25 0.25], ...   % grip point 0.72 m high: the arm holds the cup upright there (reach map, joint limits)
    'rand_xy', 0.05, 'rand_yaw', deg2rad(15));    % pose [x y top_z yaw] W (nominal), set R spread
params.cup.grip_tol = 0.02;                    % m
params.cup.grip_ang = deg2rad(15);             % rad
params.paddle.stand = [0.25 -0.75 0.80 -1.11];  % [x y z yaw] W of the handle on its stand, the blade pointing away from the robot: beside the cup's pedestal, 0.23 rad or
                                               % more to every arm joint stop from x = -0.12 m
params.paddle.grip_tol = 0.03;                 % m, handle about 10 cm long (ASSUMED)
params.paddle.handle = [0.10 0.03 0.025];      % m, length, width, height; its middle is the grip point (ASSUMED)
params.paddle.stand_size = [0.12 0.05];        % m, width of the stand's column, its top below the handle's middle
params.cup.grip_open = 0.30;                   % rad, past it a held cup is let go (plantCupObject)
params.cup.place_drop = 0.010;                 % m, the cup may fall this far onto the pedestal (ASSUMED)
params.cup.place_in = 0.008;                   % m, pushed down this far the arm still gives way (ASSUMED)
params.cup.place_ang = deg2rad(5);             % rad, tilt at which it still settles upright (ASSUMED)
params.cup.grip_closed = 0.15;                 % rad, gripper opening below which it holds the cup
params.cup.mass_water = 0.40;                  % kg
params.cup.mass_cup = 0.10;                    % kg

% Failure definitions (requirements 1.5)
params.fall.max_roll = deg2rad(30);            % rad
params.fall.max_pitch_from_slope = deg2rad(30);% rad
params.fall.min_height_ratio = 0.5;            % of nominal standing height above local terrain

% Pass levels used by +metrics
params.levels.spill_margin = struct('must', 0, 'should', 0.5);                 % CUP-04 (> must, >= should)
params.levels.waiter_rms = struct('must', deg2rad(5), 'should', deg2rad(2));    % CUP-05
params.levels.waiter_max = struct('must', deg2rad(15), 'should', deg2rad(8));   % CUP-05
params.levels.waiter_fc = 15;                                                  % Hz, CUP-05 low-pass on the specific force
params.levels.cup_pos = struct('must', 0.05, 'should', 0.02);                       % CUP-06, m RMS

% Environments (requirements 1.1): slope of the stair flight, rad
params.env.names = {'FLAT', 'S17', 'S20', 'MISSION', 'ROUGH'};
params.env.slope = [0, atan(0.17/0.28), atan(0.20/0.22), 0, 0];
% Stair flights (requirements 1.1): straight flight along +x of W, first
% riser at x_first, landings top and bottom; per-riser perturbations come
% from ScenarioBus.riser_dh / tread_dd (set R).
params.env.riser = [0, 0.17, 0.20, 0.17, 0];      % m, nominal riser per env
params.env.tread = [0, 0.28, 0.22, 0.28, 0];      % m, nominal tread per env
params.env.n_risers = [0, 6, 6, 6, 0];
% ROUGH: boards lying across the path, under the left, right or both feet.
% ScenarioBus.riser_dh changes their heights (set R), tread_dd their lengths.
params.env.board_x = 0.70 + 0.45 * (0:5);      % m, front edge of each board
params.env.board_l = 0.30;                     % m, length along the path
params.env.board_h = [0.03 0.05 0.02 0.06 0.04 0.03];   % m, height
params.env.board_side = [1 -1 0 -1 1 0];       % 1 left, -1 right, 0 full width
params.env.width = 1.2;                        % m
params.env.landing = 1.5;                      % m, top landing depth
params.env.x_first = 1.0;                      % m, first riser from the W origin (PLACEHOLDER for MISSION)
params.env.floor_size = [20 20 0.2];           % m, floor slab, top at z = 0

% Mission plan: the NOMINAL course as Mission knows it (IFACE 1.1). Mission
% never reads ScenarioBus; randomised stairs, pedestal pose and ball
% launches must be perceived. PLACEHOLDER values, owner agent 6 (Mission),
% layout of ENV-MISSION set with agent 7.
params.mission.env = 'FLAT';                   % set from cfg.env by makeSimInput users
params.mission.start_pose = [0 0 0 0];         % [x y z yaw], W
params.mission.stair_bottom_x = 1.0;           % m, first riser 1 m ahead (set N)
params.mission.top_landing_goal = [3.2 0 1.02 0];   % [x y z yaw], S17 top landing (6 x 17 cm)
params.mission.pedestal_area = [0.45 0.65 -0.60 -0.40];   % [xmin xmax ymin ymax] where the cup is looked for (prior), not the true pose
end
