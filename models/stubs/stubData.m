function s = stubData(busName)
%STUBDATA Constant, valid data for a boundary bus, used by the stub models.
%   s = stubData('RobotStateBus') returns a struct matching the bus with
%   valid = true and values of a robot standing still on flat ground
%   (contract section 9: stubs output valid, constant data). Never NaN/Inf.
dd = Simulink.data.dictionary.open('interfaces.sldd');
s = Simulink.Bus.createMATLABStruct(busName, [], [1 1], dd);
p = defaultParams();
s.valid = true;

qStand = p.robot.q_stand;
h = p.robot.base_height_stand;
pFeet = [0.33 0.33 -0.33 -0.33; -0.15 0.15 -0.15 0.15; 0.03 0.03 0.03 0.03];  % FR FL RR RL, PLACEHOLDER
qIdent = [1; 0; 0; 0];

switch busName
    case 'ActuatorCmdBus'
        s.q_des = qStand;
        % Gains of standCmd.m, so the real plant stands on the control stub.
        s.kp = [300 * ones(12, 1); 60 * ones(6, 1)];
        s.kd = [8 * ones(12, 1); 2 * ones(6, 1)];
    case 'SensorBus'
        s.imu_acc = [0; 0; p.g];
        s.q = qStand;
        s.foot_force = 60 * p.g / 4 * ones(4, 1);
        s.cup_imu_acc = [0; 0; p.g];
    case 'RobotStateBus'
        s = standingState(s, qStand, h, pFeet, qIdent);
    case 'CupStateBus'
        s.q_cup = qIdent;
        s.f_spec_cup = [0; 0; p.g];
        s.spill_margin_est = 1;
    case 'GroundTruthBus'
        s.state = standingState(s.state, qStand, h, pFeet, qIdent);
        s.state.valid = true;
        s.cup.valid = true;
        s.cup.q_cup = qIdent;
        s.cup.f_spec_cup = [0; 0; p.g];
        s.cup.spill_margin_est = 1;
        s.f_contact = [zeros(2, 4); 60 * p.g / 4 * ones(1, 4)];
        s.q_obj = repmat(qIdent, 1, 3);
    case 'LidarFrameBus'
        s.sensor_id = SensorId.LID_F;
    case 'StereoBus'
        s.vio_dpose = [0; 0; 0; qIdent];
    case 'ElevationMapBus'
        s.res = 0.05;
        s.origin = [-5; -5];
    case 'StairModelBus'
        s.direction = [1; 0];
    case 'ObjectPosesBus'
        s.q = repmat(qIdent, 1, 3);
    case 'MissionCmdBus'
        s.mode = MissionMode.STAND;
        s.gait = GaitType.STAND;
        s.goal_pose = [0; 0; h; 0];
        s.speed_scale = 1;
        s.blend_time = 0.5;
    case 'GaitScheduleBus'
        s.stance = true(4, 1);
        s.contact_horizon = true(4, 16);
        s.period = 0.5;
    case 'FootholdPlanBus'
        s.p_liftoff = pFeet;
        s.p_touchdown = pFeet;
        s.n_touchdown = repmat([0; 0; 1], 1, 4);
    case 'BodyRefBus'
        s.x_ref = repmat([0; 0; 0; 0; 0; h; zeros(6, 1)], 1, 16);
        s.p_now = [0; 0; h];
        s.q_now = qIdent;
    case 'EeRefBus'
        s.task = EeTask.POSTURE;
        s.q = qIdent;
    case 'PostureRefBus'
        s.q_nom = qStand;
        s.w_posture = ones(18, 1);
    case 'ControlDiagBus'
        s.healthy = true;
    case 'ScenarioBus'
        s.env = int32(1);
        s.mu = 0.6;
        s.payload_scale = 1;
    case 'FaultBus'
        s.map_conf_override = -1;
end
end

function s = standingState(s, qStand, h, pFeet, qIdent)
s.valid = true;
s.p_WB = [0; 0; h];
s.q_WB = qIdent;
s.q = qStand;
s.p_feet = pFeet;
s.contact = true(4, 1);
s.contact_prob = ones(4, 1);
s.p_tcp = [0.5; 0; h + 0.3];
s.q_tcp = qIdent;
s.com_W = [0; 0; h];
end
