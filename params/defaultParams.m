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
    'sigma', 0.01);                                     % m, range noise (L2 accuracy +-2 cm; sigma assumed)          % blind zone, range, LIDAR_NMAX

% Cup (requirements 1.4)
params.cup.inner_diameter = 0.08;              % m
params.cup.height = 0.10;                      % m
params.cup.water_height = 0.08;                % m
params.cup.freeboard = 0.02;                   % m (spill when wall rise >= freeboard)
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

% Environments (requirements 1.1): slope of the stair flight, rad
params.env.names = {'FLAT', 'S17', 'S20', 'MISSION'};
params.env.slope = [0, atan(0.17/0.28), atan(0.20/0.22), 0];
% Stair flights (requirements 1.1): straight flight along +x of W, first
% riser at x_first, landings top and bottom; per-riser perturbations come
% from ScenarioBus.riser_dh / tread_dd (set R).
params.env.riser = [0, 0.17, 0.20, 0.17];      % m, nominal riser per env
params.env.tread = [0, 0.28, 0.22, 0.28];      % m, nominal tread per env
params.env.n_risers = [0, 6, 6, 6];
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
params.mission.pedestal_area = [2 3 -1 1];     % [xmin xmax ymin ymax] search area, not the true pose
end
