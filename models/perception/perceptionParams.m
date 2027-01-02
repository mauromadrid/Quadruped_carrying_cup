function P = perceptionParams()
%PERCEPTIONPARAMS Parameters of the perception model (elevation map G2, stair model G3).
p = defaultParams();
P.res = 0.05;                 % MAP_RES
P.n = 200;                    % MAP_N
P.lid_f = p.sensors.lid_f;
P.lid_r = p.sensors.lid_r;
% cup on the pedestal from the wrist depth camera (cupFind.m, CUP-08)
pm = p.mission.pedestal_area;
P.cup = struct('wrist', p.sensors.wrist, 'spot', [mean(pm(1:2)); mean(pm(3:4))], 'near', 0.28, 'z_floor', 0.15, 'cup_band', 0.085, 'top_band', 0.008, ...
    'cup_span', 0.12, 'n_top', 15, 'ring_in', 0.02, 'ring_out', 0.06, 'ring_tol', 0.03, 'n_ring', 5, 'cup_height', p.cup.height, 'cup_r', p.cup.outer_radius, 'grip_height', p.cup.grip_height, ...
    'jump', 0.05, 'n_avg', 10, 'n_min', 3, 'n_lost', 10, 'near_lost', 0.15);
% paddle on its stand from the same camera (paddleFind.m)
P.pad = struct('wrist', p.sensors.wrist, 'spot', p.paddle.stand(1:3)', 'near', 0.35, 'near_z', 0.15, 'band', 0.035, 'r', p.paddle.radius, ...
    'edge', 0.008, 'offset', p.paddle.offset(1), 'area', 0.2, 'n_points', 100, 'n_handle', 10, 'v_max', 0.1, 'w_max', 0.2, 'n_still', 3, ...
    'jump', 0.05, 'n_avg', 10, 'n_min', 5, 'n_lost', 10, 'near_lost', 0.15);
P.self_box = [-0.50 0.52; -0.30 0.30; -0.65 0.35];   % base frame: points on the robot itself
P.z_min = -1.0; P.z_max = 2.5;                       % m above/below the base: keep
P.ring = [0.5 4.0];           % confidence ring around the robot (SCN-01, 0.5-4 m, decision log 2026-12-12)
P.down = sin(deg2rad(3));     % rays must point at least 3 deg down to count as top-surface points
P.band = 0.04;                % m, top band: points this close to the cell's top surface are averaged (2 sigma of range noise x 2)
P.rough_ok = 0.02;            % m, max height spread in 3x3 cells for a foothold
P.edge = 0.04;                % m, height step that counts as an edge
P.edge_margin = 2;            % cells kept away from an edge
% stair model (stairFit.m, SCN-05)
P.stair.riser_min = 0.08;     % m, smallest step counted as a riser
P.stair.riser_max = 0.30;     % m, largest
P.stair.bin = 0.01;           % m, height histogram bin
P.stair.hist_edges = -1:P.stair.bin:3;   % m, height histogram range, W
P.stair.min_cells = 6;        % flat cells (smoothed histogram) that make a level
P.stair.tol = 0.025;          % m, cell height within this of a level belongs to it
P.stair.range = 5;            % m, cells used for levels, around the robot
P.stair.span = 0.6;           % m, riser search beyond the median of the two levels
P.stair.lat_margin = 0.10;    % m, strips kept away from the stair sides
P.stair.max_gap = 0.10;       % m, cells between the two levels (riser points) skipped
P.stair.clean_std = 0.015;    % m, height spread of a cell without riser points
% ball EKF (ballEkf.m, TS_BALL)
P.stereo = p.sensors.stereo;
P.ball = p.ball;
P.paddle = p.paddle;
P.grip_closed = p.cup.grip_closed;           % rad, opening below which the gripper holds something
P.r_foot = 0.032;                          % m, as in planningParams
P.table = p.table; P.table.z = p.table.h;   % table bounce in the ball EKF: known table, its top at z (W)
P.ball_ekf = struct('q_acc', 0.02, ...      % m/s^2/sqrt(Hz), white-acceleration density (drag and spin model error; NEES-tuned)
    'impact', true, ...                     % predict paddle hits from the blade state (ballPredict)
    'spin', p.ball.spin_on > 0, ...        % spin from the ball's path (spinNet) in the prediction and in ball.w
    'q_spin', 0.30, 'sig_vspin', 0.4, ...  % as q_acc, and m/s along the table at the bounce: error of the estimated spin (40 to 60 rad/s early in the flight)
    'fit', struct('on', true, 'net', false, 'w0', [0 0 0 0 0; 0 120 -120 0 0; 0 0 0 100 -100], 'n_min', 16, 'every', 2, 'iter', 2, 'w_sd', [30 90 90], 'w_max', [150; 300; 250], 'c_bad', 2), ...   % spinFit: start values and fallback from spinNet (net) or starts at the spins w0 (columns, rad/s) and no spin while no fit holds; points before the first fit, a fit every so many, steps per fit, prior and limits of the spin (rad/s), chi-square per value of a bad fit
    'q_spin_fit', 0.10, 'sig_vspin_fit', 0.15, ...   % the same two once the fit explains the points (10 to 25 rad/s off): with the values above the planned hit jumped by up to 3 cm from frame to frame
    'ut', false, ...                        % unscented prediction (ballPredictUT), for the UKF comparison
    'sig_e', 0.05, ...                      % restitution e uncertainty
    'sig_et', 0.05, ...                     % tangential restitution e_t uncertainty
    'sig_tilt', deg2rad(1), ...             % rad, blade normal error (arm kinematics, grip)
    'sig_vpad', 0.05, ...                   % m/s, blade velocity error
    'sig_tab', 0.05, ...                    % table restitution uncertainty (both directions)
    'sig_ztab', 0.02, ...                   % m, height of the table seen from the estimated pose (0.3 to 0.5 deg of tilt at 2 m)
    'tab_in', 0.05, ...                     % m, a falling ball estimated this far inside the table bounces at once
    'sig_ppad', 0.003, ...                  % m, blade position error along its normal
    'gate', 16, ...                         % chi-square (3 dof, about 4 sigma): outside, an unmodelled hit
    'sigma_extra', 0.001, ...               % m, added to the detection noise
    'timeout', 0.1);                        % s, track lost without detections
P.spin_net = spinNetParams();
% the place at the table from its outline (tableFix, tableFit)
P.fix = struct('near', 0.5, 'frames', 20, 'wait', 1.5, 'max', int32(2), ...   % m from the place to play; 10 Hz frames per fit; s until the next one
    'small', 0.008, 'small_yaw', deg2rad(0.6), 'large', 0.25, 'turn', deg2rad(8), ...        % smaller corrections are not worth it, larger ones not believed
    'thick', p.table.thick, 'nb', 8, 'iter', 5, 'band', 0.08, 'm', [0.08 0.3], 'len', 1.0, 'n_min', 200, 'n_bin', 4, ...
    'q', 0.02, 'rim', 0.012, 'w_tol', [0.06 0.3], 'n_line', 8);    % rim: range noise makes the near edge look this much closer
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl.map = Simulink.Bus.createMATLABStruct('ElevationMapBus', [], [1 1], dd);
P.tpl.stairs = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
P.tpl.objects = Simulink.Bus.createMATLABStruct('ObjectPosesBus', [], [1 1], dd);
P.tpl.fix = Simulink.Bus.createMATLABStruct('TableFixBus', [], [1 1], dd);
P.tpl.ball = Simulink.Bus.createMATLABStruct('BallStateBus', [], [1 1], dd);
end