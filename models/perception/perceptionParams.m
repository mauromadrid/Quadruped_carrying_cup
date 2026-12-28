function P = perceptionParams()
%PERCEPTIONPARAMS Parameters of the perception model (elevation map G2, stair model G3).
p = defaultParams();
P.res = 0.05;                 % MAP_RES
P.n = 200;                    % MAP_N
P.lid_f = p.sensors.lid_f;
P.lid_r = p.sensors.lid_r;
% cup on the pedestal from the wrist depth camera (cupFind.m, CUP-08)
P.cup = struct('wrist', p.sensors.wrist, 'z_floor', 0.15, 'cup_band', 0.085, 'top_band', 0.008, ...
    'cup_span', 0.12, 'n_top', 15, 'ring_in', 0.02, 'ring_out', 0.06, 'ring_tol', 0.03, 'n_ring', 5, 'cup_height', p.cup.height, 'cup_r', p.cup.outer_radius, 'grip_height', p.cup.grip_height, ...
    'jump', 0.05, 'n_avg', 10, 'n_min', 3, 'n_lost', 10, 'near_lost', 0.15);P.self_box = [-0.50 0.52; -0.30 0.30; -0.65 0.35];   % base frame: points on the robot itself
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
P.table = p.table; P.table.z = p.table.h;   % table bounce in the ball EKF: known table, its top at z (W)
P.ball_ekf = struct('q_acc', 0.02, ...      % m/s^2/sqrt(Hz), white-acceleration density (drag and spin model error; NEES-tuned)
    'impact', true, ...                     % predict paddle hits from the blade state (ballPredict)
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
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl.map = Simulink.Bus.createMATLABStruct('ElevationMapBus', [], [1 1], dd);
P.tpl.stairs = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
P.tpl.objects = Simulink.Bus.createMATLABStruct('ObjectPosesBus', [], [1 1], dd);
P.tpl.ball = Simulink.Bus.createMATLABStruct('BallStateBus', [], [1 1], dd);
end