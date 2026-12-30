function S = portSpec()
%PORTSPEC Root ports of every subsystem model (interface contracts section 3.1).
%   S = portSpec() returns a struct with
%     S.signals : table of boundary signals (name, bus, sample-time variable,
%                 log name, log decimation). Each signal has exactly one
%                 producer and keeps the producer's rate on every port it
%                 reaches. Consumers do their own rate transitions inside.
%     S.slots   : struct array, one per slot in b2z1_top.slx, with the
%                 slot's input and output signal names and its variant
%                 choices (label -> referenced model or inline block).
%
%   Used by tools/build/buildSkeleton.m (stubs, top model) and by
%   tests/interfaces/tInterfaceCompliance.m. Real models must keep exactly
%   these root ports (names, bus types, sample times).

%            name           bus                 Ts         log name     decim.
sig = {
    'scenario',    'ScenarioBus',      'TS_CTRL', 'scenario',   1e6
    'faults',      'FaultBus',         'TS_CTRL', '',           0
    'cmd',         'ActuatorCmdBus',   'TS_CTRL', 'cmd',        1
    'sensors',     'SensorBus',        'TS_CTRL', 'sensors',    1   % logged for estimator replays (decision 2026-12-17)
    'lidar_f',     'LidarFrameBus',    'TS_MAP',  '',           0
    'lidar_r',     'LidarFrameBus',    'TS_MAP',  '',           0
    'stereo',      'StereoBus',        'TS_CAM',  '',           0
    'ball_det',    'BallDetectionBus', 'TS_BALL', 'ball_det',   1
    'wrist_depth', 'WristDepthBus',    'TS_CAM',  '',           0
    'gt',          'GroundTruthBus',   'TS_CTRL', 'gt',         1
    'est',         'RobotStateBus',    'TS_CTRL', 'est',        5
    'cup_est',     'CupStateBus',      'TS_CTRL', 'cup_est',    5
    'map',         'ElevationMapBus',  'TS_MAP',  '',           0   % logged on map_id change only (Perception, TODO)
    'stairs',      'StairModelBus',    'TS_MAP',  'stairs',     1
    'objects',     'ObjectPosesBus',   'TS_MAP',  'objects',    1
    'ball',        'BallStateBus',     'TS_BALL', 'ball',       1
    'table_fix',   'TableFixBus',      'TS_MAP',  'table_fix',  1
    'mission',     'MissionCmdBus',    'TS_PLAN', 'mission',    1
    'gait',        'GaitScheduleBus',  'TS_PLAN', 'gait',       1
    'footholds',   'FootholdPlanBus',  'TS_PLAN', 'footholds',  1
    'body_ref',    'BodyRefBus',       'TS_PLAN', 'body_ref',   1
    'ee_ref_nom',  'EeRefBus',         'TS_PLAN', '',           0
    'ee_ref',      'EeRefBus',         'TS_PLAN', 'ee_ref',     1
    'posture_ref', 'PostureRefBus',    'TS_PLAN', 'posture_ref', 1
    'diag',        'ControlDiagBus',   'TS_CTRL', 'diag',       1
    };
S.signals = cell2table(sig, 'VariableNames', {'name', 'bus', 'Ts', 'logName', 'decimation'});

% Slots of the top model. choices: {label, kind, target, owner}
%   kind 'model'  -> Model block referencing target (.slx)
%   kind 'gt'     -> inline ground-truth selector (StateSource GT only)
%   kind 'pass'   -> inline pass-through (RLResidual OFF only)
% The first choice is the default active choice in the saved top model.
slot = @(name, in, out, choices, owner) struct('name', name, 'in', {in}, ...
    'out', {out}, 'choices', {choices}, 'owner', owner);

S.slots = [
    slot('TestInputs', {}, {'scenario', 'faults'}, {
        'STUB', 'model', 'test_inputs_stub'
        'REAL', 'model', 'test_inputs'}, 'agent 7 (Test)')
    slot('Plant', {'cmd', 'scenario', 'faults'}, ...
        {'sensors', 'lidar_f', 'lidar_r', 'stereo', 'ball_det', 'wrist_depth', 'gt'}, {
        'STUB', 'model', 'b2z1_plant_stub'
        'SIM',  'model', 'b2z1_plant'}, 'agent 1 (Plant)')
    slot('StateSource', {'sensors', 'stereo', 'gt', 'table_fix'}, {'est', 'cup_est'}, {
        'GT',  'gt',    ''
        'EKF', 'model', 'estimation'}, 'agent 1 (Plant/Estimation)')
    slot('Perception', {'lidar_f', 'lidar_r', 'stereo', 'ball_det', 'wrist_depth', 'est', 'mission', 'faults'}, ...
        {'map', 'stairs', 'objects', 'ball', 'table_fix'}, {
        'STUB', 'model', 'perception_stub'
        'REAL', 'model', 'perception'}, 'agent 2 (Perception)')
    slot('Mission', {'est', 'cup_est', 'map', 'stairs', 'objects', 'ball', 'diag'}, {'mission'}, {
        'STUB', 'model', 'mission_stub'
        'REAL', 'model', 'mission'}, 'agent 6 (Mission)')
    slot('Planning', {'est', 'cup_est', 'map', 'stairs', 'objects', 'ball', 'mission'}, ...
        {'gait', 'footholds', 'body_ref', 'ee_ref_nom', 'posture_ref'}, {
        'STUB', 'model', 'planning_stub'
        'REAL', 'model', 'planning'}, 'agent 3 (Planning)')
    slot('RLResidual', {'ee_ref_nom', 'cup_est', 'gait', 'est', 'mission'}, {'ee_ref'}, {
        'OFF',    'pass',  ''
        'POLICY', 'model', 'rl_policy'}, 'agent 5 (RL)')
    slot('Control', {'est', 'cup_est', 'mission', 'gait', 'footholds', 'body_ref', 'ee_ref', 'posture_ref', 'stairs'}, ...
        {'cmd', 'diag'}, {
        'STUB', 'model', 'control_stub'
        'D',    'model', 'control_D'
        'W',    'model', 'control_W'
        'L',    'model', 'control_L'}, 'agent 4 (Control)')
    ];

% Models whose ports are a subset of their slot's ports. The EKF must not
% see ground truth, so estimation.slx has no gt input (contract rule 4).
S.portOverride = struct('estimation', struct('in', {{'sensors', 'stereo', 'table_fix'}}, ...
    'out', {{'est', 'cup_est'}}));
% Only the learned legs (control_L) take the perceived stairs; D and W get them through the planner.
for m = {'control_D', 'control_W'}
    S.portOverride.(m{1}) = struct('in', {{'est', 'cup_est', 'mission', 'gait', 'footholds', 'body_ref', 'ee_ref', 'posture_ref'}}, 'out', {{'cmd', 'diag'}});
end

% Where each referenced model lives (relative to the repo root).
S.modelDir = struct( ...
    'test_inputs_stub', 'models/stubs',  'test_inputs', 'models/test', ...
    'b2z1_plant_stub',  'models/stubs',  'b2z1_plant',  'models/plant', ...
    'estimation',       'models/estimation', ...
    'perception_stub',  'models/stubs',  'perception',  'models/perception', ...
    'mission_stub',     'models/stubs',  'mission',     'models/mission', ...
    'planning_stub',    'models/stubs',  'planning',    'models/planning', ...
    'rl_policy',        'models/rl', ...
    'control_stub',     'models/stubs',  'control_D',   'models/control', ...
    'control_W',        'models/control',  'control_L',   'models/control');

% Models that must never see ground truth (contract rule 4). StateSource GT
% is inline in the top model, so estimation is controller side as well.
S.noGroundTruth = {'estimation', 'perception', 'perception_stub', 'mission', ...
    'mission_stub', 'planning', 'planning_stub', 'rl_policy', 'control_stub', ...
    'control_D', 'control_W', 'control_L'};
end
