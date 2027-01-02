function buildPerception()
%BUILDPERCEPTION Generate models/perception/perception.slx (lidar -> elevation map, G2).
%   Logic in perceptionStep.m (map, stair model) at TS_MAP and ballEkf.m (ball
%   EKF, fun task) at TS_BALL.
mdl = 'perception';
[mdl, ports, file] = newOwnerModel(mdl);
used = {'lidar_f', 'lidar_r', 'est', 'mission'};
types = {'lf', 'Bus: LidarFrameBus'; 'lr', 'Bus: LidarFrameBus'; 'est', 'Bus: RobotStateBus'; ...
    'mission', 'Bus: MissionCmdBus'; 'map', 'Bus: ElevationMapBus'; 'stairs', 'Bus: StairModelBus'; ...
    'objects', 'Bus: ObjectPosesBus'; 'ball', 'Bus: BallStateBus'; 'tick', 'double'};
addMatlabFunction(mdl, 'Mapper', [500 40 700 360], ...
    {'function [map, stairs, objects, ball, tick] = fcn(lf, lr, est, mission)', ...
     'persistent s tk wasScan lastId', ...
     'if isempty(s), s = perceptionInit(P.n); tk = 0; wasScan = false; lastId = int32(-1); end', ...
     '[map, stairs, objects, ball, s] = perceptionStep(s, lf, lr, est, mission, P);', ...
     '% map log event (contract: on map_id change and at scan end): toggle tick', ...
     'isScan = mission.mode == MissionMode.SCAN;', ...
     'if (wasScan && ~isScan) || map.map_id ~= lastId, tk = 1 - tk; end', ...
     'wasScan = isScan; lastId = map.map_id; tick = tk;'}, ...
    types, 'TS_MAP', {'P'});
for i = 1:numel(used)
    src = [used{i} '/1'];
    if ~strcmp(get_param(ports.in.(used{i}), 'SampleTime'), 'TS_MAP')
        p = get_param(ports.in.(used{i}), 'Position');
        add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rt_' used{i}], ...
            'Position', [300 p(2) - 5 330 p(2) + 20], 'OutPortSampleTime', 'TS_MAP');
        add_line(mdl, src, ['rt_' used{i} '/1']);
        src = ['rt_' used{i} '/1'];
    end
    add_line(mdl, src, sprintf('Mapper/%d', i));
end
add_line(mdl, 'Mapper/1', 'map/1');
add_line(mdl, 'Mapper/2', 'stairs/1');
% cup and pedestal (cupFind.m) and the paddle (paddleFind.m) from the wrist depth camera at TS_MAP
addMatlabFunction(mdl, 'CupFinder', [760 120 900 200], ...
    {'function objects = fcn(wd, est, obj)', ...
     'persistent s sp', ...
     'if isempty(s), s = cupFindInit(); sp = paddleFindInit(); end', ...
     '[ob, s] = cupFind(s, wd, est, obj, P.cup);', ...
     '[objects, sp] = paddleFind(sp, wd, est, ob, P.pad);'}, ...
    {'wd', 'Bus: WristDepthBus'; 'est', 'Bus: RobotStateBus'; 'obj', 'Bus: ObjectPosesBus'; 'objects', 'Bus: ObjectPosesBus'}, 'TS_MAP', {'P'});
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rt_wrist_depth'], ...
    'Position', [600 125 630 150], 'OutPortSampleTime', 'TS_MAP', 'Deterministic', 'off');   % 30 ms -> 100 ms: not a multiple, the newest frame is taken
add_line(mdl, 'wrist_depth/1', 'rt_wrist_depth/1');
add_line(mdl, 'rt_wrist_depth/1', 'CupFinder/1');
add_line(mdl, 'rt_est/1', 'CupFinder/2');
add_line(mdl, 'Mapper/3', 'CupFinder/3');
add_line(mdl, 'CupFinder/1', 'objects/1');% map log: a triggered subsystem samples the map on each tick toggle; the
% signal inside is logged as 'map' (only at those events, not at 10 Hz)
ml = [mdl '/map_log'];
add_block('simulink/Ports & Subsystems/Triggered Subsystem', ml, 'Position', [760 300 860 360]);
set_param([ml '/Trigger'], 'TriggerType', 'either');
set_param([ml '/In1'], 'OutDataTypeStr', 'Bus: ElevationMapBus');
lh = get_param([ml '/In1'], 'LineHandles');
set_param(lh.Outport, 'Name', 'map');
ph = get_param([ml '/In1'], 'PortHandles');
set_param(ph.Outport, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'map');
add_line(mdl, 'Mapper/1', 'map_log/1');
add_line(mdl, 'Mapper/5', 'map_log/Trigger');
add_block('simulink/Sinks/Terminator', [mdl '/term_map_log'], 'Position', [900 320 920 334]);
add_line(mdl, 'map_log/1', 'term_map_log/1');
add_block('simulink/Sinks/Terminator', [mdl '/term_ball_map'], 'Position', [760 220 780 234]);
add_line(mdl, 'Mapper/4', 'term_ball_map/1');
% the robot's place at the table (tableFix.m) at TS_MAP
addMatlabFunction(mdl, 'TableFinder', [760 380 900 460], ...
    {'function fx = fcn(lf, lr, est, mission)', ...
     'persistent s', ...
     'if isempty(s), s = tableFixInit(P.tpl.fix); end', ...
     '[fx, s] = tableFix(s, lf, lr, est, mission, P);'}, ...
    {'lf', 'Bus: LidarFrameBus'; 'lr', 'Bus: LidarFrameBus'; 'est', 'Bus: RobotStateBus'; 'mission', 'Bus: MissionCmdBus'; 'fx', 'Bus: TableFixBus'}, 'TS_MAP', {'P'});
for i = 1:numel(used)
    src = [used{i} '/1'];
    if ~strcmp(get_param(ports.in.(used{i}), 'SampleTime'), 'TS_MAP'), src = ['rt_' src]; end %#ok<AGROW>
    add_line(mdl, src, sprintf('TableFinder/%d', i));
end
add_line(mdl, 'TableFinder/1', 'table_fix/1');
% ball EKF at TS_BALL (fun task): stereo detections + base pose -> BallStateBus
add_block('simulink/Sources/Digital Clock', [mdl '/clock_ball'], 'Position', [380 420 420 440], 'SampleTime', 'TS_BALL');
addMatlabFunction(mdl, 'BallEkf', [500 420 700 540], ...
    {'function ball = fcn(t, det, est, mission)', ...
     'persistent s', ...
     'if isempty(s), s = ballEkfInit(); end', ...
     '% the estimator cannot tell a paddle in the hand: the mission says which tool it carries', ...
     'if mission.grasp_target == ObjectId.PADDLE && est.gripper_q < P.grip_closed, est.held_object = ObjectId.PADDLE; end', ...
     'Pb = P; Pb.table.z = tableHeight(P.table, est, P.r_foot);     % from the ground under the feet', ...
     '[s, ball] = ballEkf(s, t, det, est, Pb);'}, ...
    {'det', 'Bus: BallDetectionBus'; 'est', 'Bus: RobotStateBus'; 'mission', 'Bus: MissionCmdBus'; 'ball', 'Bus: BallStateBus'}, 'TS_BALL', {'P'});
add_line(mdl, 'clock_ball/1', 'BallEkf/1');
add_line(mdl, 'ball_det/1', 'BallEkf/2');
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rt_est_ball'], ...
    'Position', [400 470 430 495], 'OutPortSampleTime', 'TS_BALL');
add_line(mdl, 'est/1', 'rt_est_ball/1');
add_line(mdl, 'rt_est_ball/1', 'BallEkf/3');
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rt_mission_ball'], ...
    'Position', [400 505 430 530], 'OutPortSampleTime', 'TS_BALL');
add_line(mdl, 'mission/1', 'rt_mission_ball/1');
add_line(mdl, 'rt_mission_ball/1', 'BallEkf/4');
add_line(mdl, 'BallEkf/1', 'ball/1');
used{end + 1} = 'ball_det';
used{end + 1} = 'wrist_depth';
names = fieldnames(ports.in);
for i = 1:numel(names)
    if ~any(strcmp(names{i}, used))
        p = get_param(ports.in.(names{i}), 'Position');
        add_block('simulink/Sinks/Terminator', [mdl '/term_' names{i}], 'Position', [120 p(2) 140 p(2) + 14]);
        add_line(mdl, [names{i} '/1'], ['term_' names{i} '/1']);
    end
end
hws = get_param(mdl, 'ModelWorkspace');
hws.DataSource = 'MATLAB Code';
hws.MATLABCode = 'P = perceptionParams();';
reload(hws);
set_param(mdl, 'Description', 'Perception (G2: elevation map). Generated by tools/perception/buildPerception.m; edit perceptionStep.m.');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('buildPerception: wrote %s\n', file);
end