function ddPath = defineInterfaces()
%DEFINEINTERFACES Generate interfaces/interfaces.sldd from the interface contracts.
%   ddPath = defineInterfaces() rebuilds the data dictionary that every model
%   links: boundary buses, enums, dimension and timing constants, the shared
%   configuration set and IFACE_VERSION. This file is the single source of
%   truth for docs/design/interface-contracts.md (sections 2, 4, 5, 7).
%
%   Rules (contract section 0): every bus carries t (double, s) and valid
%   (boolean) as its first two elements; fixed sizes only; SI units.
%   Changing a bus: log it in docs/reference/decisions.md and bump
%   IFACE_VERSION (minor = field appended at the end, major = rename/remove).

IFACE_VERSION = '1.6';   % 1.6: GaitType.LEARNED (controller L's policy moves the legs, planning follows the body); 1.5: MissionCmdBus.aim_point (returns to any point on the table); 1.4: TableFixBus, Perception -> StateSource (place at the table from the lidar); 1.3: ScenarioBus.launch_side, launch_spin, GroundTruthBus.w_ball, BallStateBus.w (harder balls, spin); 1.2: TS_CTRL 1 kHz -> 500 Hz for NFR-05 (decision 2026-12-12); 1.1: Mission no longer reads ScenarioBus (decision 2026-12-10)

here = fileparts(mfilename('fullpath'));
ddPath = fullfile(here, 'interfaces.sldd');

% Start from a clean dictionary so removed entries do not linger.
Simulink.data.dictionary.closeAll('interfaces.sldd', '-discard');
% Drop enum classes registered by the old dictionary, so the new definitions
% are used in this session (avoids "defined externally" warnings).
enumNames = enumSpec();
for k = 1:size(enumNames, 1)
    try
        Simulink.clearIntEnumType(enumNames{k, 1});
    catch
        % not loaded, or instances still in a workspace: harmless
    end
end
if isfile(ddPath)
    delete(ddPath);
end
dd = Simulink.data.dictionary.create(ddPath);
cleanup = onCleanup(@() close(dd));
design = getSection(dd, 'Design Data');

%% Constants (contract section 2)
C = interfaceConstants();
names = fieldnames(C);
for k = 1:numel(names)
    addEntry(design, names{k}, C.(names{k}));
end
addEntry(design, 'IFACE_VERSION', IFACE_VERSION);

%% Enumerations (contract section 5)
enums = enumSpec();
for k = 1:size(enums, 1)
    addEntry(design, enums{k, 1}, makeEnum(enums{k, 2}, enums{k, 3}));
end

%% Buses (contract sections 4 and 7). Nested buses must come after their children.
buses = busSpec(C);
for k = 1:size(buses, 1)
    addEntry(design, buses{k, 1}, makeBus(buses{k, 2}, buses{k, 3}));
end

%% Shared configuration set (solver etc. owned by the Plant agent)
cfgSec = getSection(dd, 'Configurations');
addEntry(cfgSec, 'b2z1_config', makeConfigSet());

saveChanges(dd);
clear cleanup
fprintf('defineInterfaces: wrote %s (IFACE_VERSION %s, %d buses, %d enums)\n', ...
    ddPath, IFACE_VERSION, size(buses, 1), size(enums, 1));
end

% -------------------------------------------------------------------------
function C = interfaceConstants()
C.N_J        = 18;
C.N_FEET     = 4;
C.N_MPC      = 16;
C.DT_MPC     = 0.03;
C.MAP_N      = 200;
C.MAP_RES    = 0.05;
C.LIDAR_NMAX = 8192;
C.DEPTH_W    = 160;
C.DEPTH_H    = 100;
C.WRIST_W    = 160;
C.WRIST_H    = 120;
C.N_STAIR_MAX = 10;
C.N_OBJ      = 3;
C.RL_HIST    = 10;
C.N_LAUNCH_MAX = 32;   % launcher schedule length (contract section 7)
C.TS_CTRL    = 0.002;    % 500 Hz since IFACE 1.2 (NFR-05, contract decision 3)
C.TS_MPC     = 0.01;
C.TS_PLAN    = 0.02;
C.TS_BALL    = 0.01;
C.TS_CAM     = 0.03;
C.TS_MAP     = 0.1;
end

% -------------------------------------------------------------------------
function E = enumSpec()
% {name, {values}, description}
E = {
    'MissionMode',     {'IDLE','STAND','SCAN','WALK','APPROACH_PEDESTAL','PICK_CUP', ...
                        'CLIMB','DESCEND','PLACE','PICK_PADDLE','TABLE_TENNIS', ...
                        'RECOVER','DONE','FAILED'}, 'Top-level task (Mission)'
    'GaitType',        {'STAND','TROT','CRAWL','STEP_ADJUST','LEARNED'}, 'Gait'
    'TaskWeightSet',   {'DEFAULT','CUP_PRIORITY','STRIKE','SCAN','GRASP'}, 'WBC weight preset'
    'EeTask',          {'OFF','POSTURE','GRASP','CARRY_CUP','STRIKE','SCAN_LOOK'}, 'Arm task'
    'ObjectId',        {'NONE','CUP','PADDLE','PEDESTAL'}, 'Tracked/held object'
    'StateSourceType', {'GT','EKF'}, 'State source variant'
    'SensorId',        {'LID_F','LID_R','STEREO','WRIST'}, 'Sensor id'
    'BallEvent',       {'NONE','LAUNCH','TABLE','PADDLE','NET','OUT'}, 'Ball event'
    };
end

function e = makeEnum(values, desc)
e = Simulink.data.dictionary.EnumTypeDefinition;
for k = 1:numel(values)
    appendEnumeral(e, values{k}, k - 1, '');
end
removeEnumeral(e, 1);              % the default 'enum1' placeholder
e.DefaultValue = values{1};
e.StorageType = 'int32';
e.Description = desc;
end

% -------------------------------------------------------------------------
function B = busSpec(C)
% {busName, description, elements}; elements = {name, type, dims, unit, description}
nj = C.N_J; nf = C.N_FEET;
B = {};

B(end+1, :) = {'ActuatorCmdBus', 'Control -> Plant, 1 kHz. tau = tau_ff + kp*(q_des-q) + kd*(qd_des-qd)', {
    'tau_ff',            'double',  nj, 'N*m',      'Feedforward torque'
    'q_des',             'double',  nj, 'rad',      'Joint position target'
    'qd_des',            'double',  nj, 'rad/s',    'Joint velocity target'
    'kp',                'double',  nj, 'N*m/rad',  'Joint stiffness (0 = torque control)'
    'kd',                'double',  nj, 'N*m*s/rad','Joint damping'
    'gripper_cmd',       'double',  1,  'm',        'Gripper opening target (0 = closed)'
    'gripper_force_max', 'double',  1,  'N',        'Grip force limit'
    'damping_mode',      'boolean', 1,  '',         'Safe stop: pure joint damping'
    }};

B(end+1, :) = {'SensorBus', 'Plant -> Estimation, 1 kHz', {
    'imu_acc',      'double',  3,  'm/s^2', 'Specific force, IMU frame'
    'imu_gyro',     'double',  3,  'rad/s', 'Angular rate, IMU frame'
    'q',            'double',  nj, 'rad',   'Joint encoders'
    'qd',           'double',  nj, 'rad/s', 'Joint velocities'
    'tau_meas',     'double',  nj, 'N*m',   'Joint torque estimate'
    'foot_force',   'double',  nf, 'N',     'Foot contact force magnitude'
    'gripper_q',    'double',  1,  'm',     'Gripper opening'
    'holding',      'boolean', 1,  '',      'Object held (weld active)'
    'cup_imu_acc',  'double',  3,  'm/s^2', 'Specific force at the cup, CUP_IMU frame'
    'cup_imu_gyro', 'double',  3,  'rad/s', 'Angular rate at the cup'
    }};

B(end+1, :) = {'LidarFrameBus', 'Plant -> Perception, 10 Hz, one per lidar', {
    'points',    'single',         [C.LIDAR_NMAX 3], 'm', 'Points in lidar frame, zero padded'
    'count',     'int32',          1,                '',  'Valid points'
    'sensor_id', 'Enum: SensorId', 1,                '',  'LID_F or LID_R'
    }};

B(end+1, :) = {'StereoBus', 'Plant -> Perception/Estimation, 33 Hz', {
    'depth',     'single', [C.DEPTH_H C.DEPTH_W], 'm',  'Depth image, optical frame, 0 = no return'
    'vio_dpose', 'double', 7,                     '',   '[dx dy dz qw qx qy qz] since last frame'
    'vio_cov',   'double', 6,                     '',   'Diagonal covariance of vio_dpose'
    }};

B(end+1, :) = {'BallDetectionBus', 'Plant -> Perception, 100 Hz', {
    'p_cam',    'double',  3, 'm', 'Ball centre in STEREO frame'
    'detected', 'boolean', 1, '',  'False on dropout or out of view'
    }};

B(end+1, :) = {'WristDepthBus', 'Plant -> Perception, 33 Hz', {
    'depth', 'single', [C.WRIST_H C.WRIST_W], 'm', 'Wrist depth image, optical frame'
    }};

B(end+1, :) = {'RobotStateBus', 'StateSource -> everyone, 1 kHz', {
    'source',       'Enum: StateSourceType', 1,      '',      'GT or EKF'
    'p_WB',         'double',  3,      'm',     'Base position, W'
    'q_WB',         'double',  4,      '',      'Base orientation [w x y z], B to W'
    'v_WB',         'double',  3,      'm/s',   'Base linear velocity, W'
    'w_B',          'double',  3,      'rad/s', 'Base angular velocity, B'
    'a_WB',         'double',  3,      'm/s^2', 'Base linear acceleration (gravity removed), W'
    'q',            'double',  nj,     'rad',   'Joint positions'
    'qd',           'double',  nj,     'rad/s', 'Joint velocities'
    'gripper_q',    'double',  1,      'm',     'Gripper opening'
    'p_feet',       'double',  [3 nf], 'm',     'Foot sphere centres, W'
    'v_feet',       'double',  [3 nf], 'm/s',   'Foot velocities, W'
    'contact',      'boolean', nf,     '',      'Contact estimate'
    'contact_prob', 'double',  nf,     '',      'Contact probability'
    'p_tcp',        'double',  3,      'm',     'TCP position, W'
    'q_tcp',        'double',  4,      '',      'TCP orientation, W'
    'twist_tcp',    'double',  6,      '',      'TCP [v; omega], W'
    'held_object',  'Enum: ObjectId', 1, '',    'Held object'
    'com_W',        'double',  3,      'm',     'Whole-robot CoM incl. held object, W'
    'P_base_diag',  'double',  12,     '',      'EKF covariance diagonal (zeros for GT)'
    }};

B(end+1, :) = {'CupStateBus', 'StateSource -> Mission, Planning, RLResidual, Control, 1 kHz', {
    'active',           'boolean', 1, '',      'Cup held'
    'p_cup',            'double',  3, 'm',     'Cup frame position, W'
    'q_cup',            'double',  4, '',      'Cup frame orientation, W'
    'f_spec_cup',       'double',  3, 'm/s^2', 'Specific force at the cup, W'
    'waiter_err',       'double',  1, 'rad',   'Angle between cup axis and specific force'
    'slosh_ang',        'double',  2, 'rad',   'Pendulum angles about cup x, y'
    'slosh_rate',       'double',  2, 'rad/s', 'Pendulum rates'
    'wall_rise_est',    'double',  1, 'm',     'Max water rise at the wall'
    'spill_margin_est', 'double',  1, '',      '1 - wall_rise_est / freeboard'
    }};

B(end+1, :) = {'GroundTruthBus', 'Plant -> GT variant, logging, 1 kHz', {
    'state',                 'Bus: RobotStateBus', 1,      '',    'True robot state'
    'cup',                   'Bus: CupStateBus',   1,      '',    'True cup state'
    'f_contact',             'double',  [3 nf],  'N',   'True foot contact forces, W'
    'foot_slip',             'double',  nf,      'm',   'Tangential displacement since touchdown'
    'nonfoot_contact',       'boolean', 1,       '',    'Leg/body link touching ground (fall)'
    'arm_contact',           'boolean', 1,       '',    'Arm/gripper touching environment'
    'swing_collision_count', 'int32',   1,       '',    'Cumulative swing foot hits'
    'tau_applied',           'double',  nj,      'N*m', 'Torque after motor model'
    'terrain_h_feet',        'double',  nf,      'm',   'Terrain height below each foot'
    'p_ball',                'double',  3,       'm',   'True ball position, W'
    'v_ball',                'double',  3,       'm/s', 'True ball velocity, W'
    'w_ball',                'double',  3,       'rad/s', 'True ball spin, W'
    'ball_event',            'Enum: BallEvent', 1, '',  'Last ball event'
    'p_obj',                 'double',  [3 C.N_OBJ], 'm', 'True object positions (cup, paddle, pedestal)'
    'q_obj',                 'double',  [4 C.N_OBJ], '',  'True object orientations'
    'push_active',           'boolean', 1,       '',    'Disturbance being applied'
    }};

B(end+1, :) = {'ElevationMapBus', 'Perception -> Planning, Mission, 10 Hz', {
    'origin',         'double',  2,                 'm',   'x, y of cell (1,1) centre, W'
    'res',            'double',  1,                 'm',   'Cell size'
    'height',         'single',  [C.MAP_N C.MAP_N], 'm',   'Cell height, W (unobserved = 0)'
    'variance',       'single',  [C.MAP_N C.MAP_N], 'm^2', 'Height variance'
    'observed',       'boolean', [C.MAP_N C.MAP_N], '',    'Cell observed'
    'foothold_score', 'single',  [C.MAP_N C.MAP_N], '',    '1 = flat, far from edges'
    'confidence',     'double',  1,                 '',    'Global map quality'
    'map_id',         'int32',   1,                 '',    'Increments on re-centre or reset'
    }};

B(end+1, :) = {'StairModelBus', 'Perception -> Planning, Mission, 10 Hz', {
    'detected',   'boolean', 1,                    '',  'Stairs found'
    'n_steps',    'int32',   1,                    '',  'Risers found'
    'direction',  'double',  2,                    '',  'Unit ascent direction, W'
    'riser_h',    'double',  C.N_STAIR_MAX,        'm', 'Per-riser height'
    'tread_d',    'double',  C.N_STAIR_MAX,        'm', 'Per-tread depth'
    'nosing',     'double',  [3 2 C.N_STAIR_MAX],  'm', 'Left/right end of each nosing line, W'
    'width',      'double',  1,                    'm', 'Stair width'
    'landing_z',  'double',  2,                    'm', 'Bottom and top landing heights'
    'confidence', 'double',  1,                    '',  'Stair model confidence'
    }};

B(end+1, :) = {'ObjectPosesBus', 'Perception -> Planning, Mission, 10 Hz (ObjectId order: cup, paddle, pedestal)', {
    'p',          'double',  [3 C.N_OBJ], 'm', 'Object positions, W'
    'q',          'double',  [4 C.N_OBJ], '',  'Object orientations, W'
    'seen',       'boolean', C.N_OBJ,     '',  'Seen'
    'confidence', 'double',  C.N_OBJ,     '',  'Pose confidence'
    }};

B(end+1, :) = {'BallStateBus', 'Perception -> Planning, Mission, 100 Hz', {
    'p',         'double',  3, 'm',   'Ball position at t, W'
    'v',         'double',  3, 'm/s', 'Ball velocity at t, W'
    'w',         'double',  3, 'rad/s', 'Ball spin at t, W (spinNet, held from the near table edge on)'
    'P_diag',    'double',  6, '',    'Covariance diagonal'
    'tracking',  'boolean', 1, '',    'Track established'
    'n_bounces', 'int32',   1, '',    'Table bounces since launch'
    }};

B(end+1, :) = {'TableFixBus', 'Perception -> StateSource (EKF), 10 Hz: correction of the estimated place at the table, p -> Rz(yaw) (p - from) + to', {
    'id',   'int32',  1, '',    'Counts the corrections, 0: none yet'
    'yaw',  'double', 1, 'rad', 'Turn about z'
    'from', 'double', 3, 'm',   'Middle of the near table edge as seen with the estimated pose, W'
    'to',   'double', 3, 'm',   'Where it is, W'
    }};

B(end+1, :) = {'MissionCmdBus', 'Mission -> Perception, Planning, RLResidual, Control, 50 Hz', {
    'mode',          'Enum: MissionMode',   1, '',    'Top-level task'
    'gait',          'Enum: GaitType',      1, '',    'Gait'
    'weight_set',    'Enum: TaskWeightSet', 1, '',    'WBC weight preset'
    'goal_pose',     'double',  4, '',  '[x y z yaw] base goal, W'
    'speed_scale',   'double',  1, '',  'Global slow-down 0-1'
    'ee_task',       'Enum: EeTask',        1, '',    'Arm task'
    'grasp_target',  'Enum: ObjectId',      1, '',    'Grasp target'
    'gripper_close', 'boolean', 1, '',  'Close gripper'
    'scan_request',  'boolean', 1, '',  'Rising edge starts a scan'
    'map_freeze',    'boolean', 1, '',  'Keep map fixed'
    'strike_enable', 'boolean', 1, '',  'Fun task strike enable'
    'target_zone',   'int32',   1, '',  '-1 keep-up, 0 middle, 1 left, 2 right, 3 aim_point'
    'blend_time',    'double',  1, 's', 'Blend duration after a switch'
    'switch_count',  'int32',   1, '',  'Increments on every mode/gait change'
    'estop',         'boolean', 1, '',  'Sets damping_mode'
    'aim_point',     'double',  2, 'm', 'target_zone 3: where returned balls shall land, [behind the near table edge; left of the centre line]'
    }};

B(end+1, :) = {'GaitScheduleBus', 'Planning -> Control, RLResidual, 50 Hz', {
    'gait',            'Enum: GaitType', 1, '',  'Active gait'
    'phase',           'double',  nf,            '',  'Per-leg phase 0-1'
    'stance',          'boolean', nf,            '',  'Scheduled stance now'
    'contact_horizon', 'boolean', [nf C.N_MPC],  '',  'Scheduled contact per MPC step'
    't_to_touchdown',  'double',  nf,            's', '0 in stance'
    't_to_liftoff',    'double',  nf,            's', '0 in swing'
    'period',          'double',  1,             's', 'Gait cycle time'
    }};

B(end+1, :) = {'FootholdPlanBus', 'Planning -> Control, 50 Hz', {
    'p_liftoff',   'double', [3 nf], 'm', 'Liftoff points, W'
    'p_touchdown', 'double', [3 nf], 'm', 'Planned footholds, W'
    'n_touchdown', 'double', [3 nf], '',  'Terrain normal at foothold, W'
    't_liftoff',   'double', nf,     's', 'Absolute liftoff times'
    't_touchdown', 'double', nf,     's', 'Absolute touchdown times'
    'apex_h',      'double', nf,     'm', 'Swing clearance'
    'swing_via',   'double', [3 nf], 'm', 'Extra via point, W'
    }};

B(end+1, :) = {'BodyRefBus', 'Planning -> Control, 50 Hz', {
    'x_ref', 'double', [12 C.N_MPC], '',      'SRBD state per MPC step [rpy; p_W; omega_W; v_W]'
    'p_now', 'double', 3,            'm',     'Current reference position, W'
    'q_now', 'double', 4,            '',      'Current reference orientation, W'
    'v_now', 'double', 3,            'm/s',   'Current reference velocity, W'
    'w_now', 'double', 3,            'rad/s', 'Current reference angular velocity, B'
    }};

B(end+1, :) = {'EeRefBus', 'Planning -> RLResidual (nominal), RLResidual -> Control (final), 50 Hz, TCP', {
    'task',      'Enum: EeTask', 1, '',  'Arm task'
    'p',         'double', 3, 'm',  'Target TCP position, W'
    'q',         'double', 4, '',   'Target TCP orientation, W'
    'twist',     'double', 6, '',   'Feedforward [v; omega], W'
    'acc',       'double', 6, '',   'Feedforward acceleration, W'
    'w_task',    'double', 6, '',   'Per-axis task weight'
    't_hit',     'double', 1, 's',  'Strike time (absolute)'
    'wrench_ff', 'double', 6, '',   'Expected load at the TCP, W'
    'residual',  'double', 5, '',   'RL correction applied'
    }};

B(end+1, :) = {'PostureRefBus', 'Planning -> Control, 50 Hz', {
    'q_nom',     'double', nj, 'rad', 'Nominal joint posture'
    'w_posture', 'double', nj, '',    'Posture weights'
    }};

B(end+1, :) = {'MpcOutBus', 'Internal to Control W, logged, 100 Hz', {
    'f_grf',         'double', [3 nf],          'N', 'First-step ground reaction forces, W'
    'f_grf_horizon', 'double', [3 nf C.N_MPC],  'N', 'GRFs over the horizon'
    'status',        'int32',  1,               '',  'Solver status'
    'solve_time',    'double', 1,               's', 'Solve time'
    'iterations',    'int32',  1,               '',  'Iterations'
    }};

B(end+1, :) = {'ControlDiagBus', 'Control -> Mission, logging, 1 kHz', {
    'qp_status',      'int32',   1,  '',  '0 ok, else solver code'
    'qp_solve_time',  'double',  1,  's', 'QP solve time'
    'mpc_solve_time', 'double',  1,  's', 'Latest MPC solve time (0 for D)'
    'tau_sat',        'boolean', nj, '',  'Torque at the limit'
    'friction_ratio', 'double',  nf, '',  'Tangential / (mu*normal)'
    'task_err_base',  'double',  6,  '',  'Base pose error'
    'task_err_ee',    'double',  6,  '',  'TCP pose error'
    'healthy',        'boolean', 1,  '',  'False triggers Mission recovery'
    }};

B(end+1, :) = {'ScenarioBus', 'TestHarness -> Plant, Mission, 1 kHz (held)', {
    'env',            'int32',  1,                    '',    '1 FLAT, 2 S17, 3 S20, 4 MISSION'
    'seed',           'int32',  1,                    '',    'Random seed'
    'mu',             'double', 1,                    '',    'Foot friction coefficient'
    'riser_dh',       'double', C.N_STAIR_MAX,        'm',   'Per-riser height perturbation'
    'tread_dd',       'double', C.N_STAIR_MAX,        'm',   'Per-tread depth perturbation'
    'payload_scale',  'double', 1,                    '',    'Payload mass scale'
    'start_pose',     'double', 4,                    '',    '[x y z yaw] start, W'
    'pedestal_pose',  'double', 4,                    '',    '[x y z yaw] pedestal, W'
    'launch_count',   'int32',  1,                    '',    'Balls scheduled'
    'launch_t',       'double', C.N_LAUNCH_MAX,       's',   'Launch times'
    'launch_speed',   'double', C.N_LAUNCH_MAX,       'm/s', 'Launch speeds'
    'launch_aim',     'double', [2 C.N_LAUNCH_MAX],   'm',   'Aim offsets [y; z]'
    'launch_side',    'double', C.N_LAUNCH_MAX,       'm',   'Nozzle to the left of its place (seen by the robot): angled balls'
    'launch_spin',    'double', [3 C.N_LAUNCH_MAX],   'rad/s', 'Spin at launch, axes of the play frame'
    }};

B(end+1, :) = {'FaultBus', 'TestHarness -> Plant, Perception, 1 kHz', {
    'push_wrench',       'double',  6, '',  'Push [f; m] on the base, W'
    'map_conf_override', 'double',  1, '',  'Injected map confidence (< 0 = off)'
    'sensor_dropout',    'boolean', 4, '',  'Dropout by SensorId'
    }};

B(end+1, :) = {'BaseReplayBus', 'RL training model base replay (same fields as RobotStateBus base part)', {
    'p_WB', 'double', 3, 'm',     'Base position, W'
    'q_WB', 'double', 4, '',      'Base orientation'
    'v_WB', 'double', 3, 'm/s',   'Base linear velocity, W'
    'w_B',  'double', 3, 'rad/s', 'Base angular velocity, B'
    'a_WB', 'double', 3, 'm/s^2', 'Base linear acceleration, W'
    }};
end

function bus = makeBus(desc, spec)
common = {
    't',     'double',  1, 's', 'Sim time the data refers to'
    'valid', 'boolean', 1, '',  'Data valid'
    };
spec = [common; spec];
els = Simulink.BusElement.empty;
for k = 1:size(spec, 1)
    e = Simulink.BusElement;
    e.Name = spec{k, 1};
    e.DataType = spec{k, 2};
    e.Dimensions = spec{k, 3};
    e.Unit = spec{k, 4};
    e.Description = spec{k, 5};
    els(end+1) = e; %#ok<AGROW>
end
bus = Simulink.Bus;
bus.Description = desc;
bus.Elements = els;
end

% -------------------------------------------------------------------------
function cs = makeConfigSet()
% Shared by every model through a configuration reference. Solver settings
% are owned by the Plant agent; stubs are discrete so any solver works.
cs = Simulink.ConfigSet;
cs.Name = 'b2z1_config';
set_param(cs, 'SolverType', 'Variable-step');
set_param(cs, 'Solver', 'VariableStepAuto');
set_param(cs, 'MaxStep', '1e-3');
set_param(cs, 'StopTime', '1');
% optimised simulation code: without it Simulink reported solve times 5 times too long (NFR-04)
set_param(cs, 'SimCompilerOptimization', 'on');
set_param(cs, 'BuildConfiguration', 'Faster Runs');
set_param(cs, 'SignalLogging', 'on');
set_param(cs, 'SignalLoggingName', 'logsout');
set_param(cs, 'SaveFormat', 'Dataset');
set_param(cs, 'ReturnWorkspaceOutputs', 'on');
set_param(cs, 'StrictBusMsg', 'ErrorOnBusTreatedAsVector');
set_param(cs, 'UnconnectedInputMsg', 'error');
set_param(cs, 'UnconnectedOutputMsg', 'error');
set_param(cs, 'UnconnectedLineMsg', 'error');
set_param(cs, 'SignalInfNanChecking', 'warning');
set_param(cs, 'MultiTaskRateTransMsg', 'error');
set_param(cs, 'SingleTaskRateTransMsg', 'error');
set_param(cs, 'ModelReferenceNumInstancesAllowed', 'Multi');
% Each referenced model gets per-port output functions, so a port without
% direct feedthrough (the plant's delayed cmd input) does not close an
% artificial algebraic loop through the controller.
set_param(cs, 'ModelReferenceMinAlgLoopOccurrences', 'on');
% The Simscape component (needed by the Simscape Multibody plant) only
% appears in a config set once a model holds a Simscape block: take it from
% a scratch model.
tmp = 'b2z1_cfg_scratch';
if bdIsLoaded(tmp), close_system(tmp, 0); end
new_system(tmp);
add_block('sm_lib/Frames and Transforms/World Frame', [tmp '/W']);
attachComponent(cs, copy(getComponent(getActiveConfigSet(tmp), 'Simscape')));
close_system(tmp, 0);
set_param(cs, 'SimscapeLogType', 'none');   % not supported in referenced models
end
