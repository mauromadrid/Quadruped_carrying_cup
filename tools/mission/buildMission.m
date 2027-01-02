function buildMission()
%BUILDMISSION Generate models/mission/mission.slx: the mission's Stateflow chart.
%   STAND -> SCAN -> WALK -> DONE, or when the scan found stairs (the mission
%   course, ENV-MISSION: the cup's pedestal stands before them; CUP-08, MIS-01):
%   STAND -> SCAN -> APPROACH_PEDESTAL -> PICK_CUP -> CLIMB -> AT_TOP -> DESCEND
%   (backward, with the cup) -> DONE; FAILED when
%   the controller reports unhealthy (emergency stop), NO_CUP (mode FAILED, but standing)
%   when the pick-up takes too long. Chart
%   inputs are reduced signals (base height, map confidence, distances to the
%   goals, controller health, cup seen, gripper and hand height);
%   missionCmd.m turns the mode into a MissionCmdBus. Runs at TS_PLAN.
mdl = 'mission';
[mdl, ports, file] = newOwnerModel(mdl);
add_block('simulink/Sources/Digital Clock', [mdl '/clock'], 'Position', [200 10 240 30], 'SampleTime', 'TS_PLAN');
% --- reduce the inputs -----------------------------------------------------
addMatlabFunction(mdl, 'Inputs', [300 40 420 200], ...
    {'function [z, conf, dist, healthy, dApp, seen, grip, lift, stairs, atTop, atBot, vHand, onFeet, held, dRet, dPlay, ePlay, noBall, hasPad] = fcn(est, map, diag, obj, st, track)', ...
     'persistent nb', ...
     'if isempty(nb), nb = 0; end', ...
     'if track, nb = 0; else, nb = nb + 0.02; end      % TS_PLAN', ...
     'noBall = nb;', ...
     'dPlay = norm(est.p_WB(1:2) - P.play(1:2));', ...
     'q = est.q_WB; ey = atan2(2 * (q(1) * q(4) + q(2) * q(3)), 1 - 2 * (q(3)^2 + q(4)^2)) - P.play(4);', ...
     'ePlay = abs(atan2(sin(ey), cos(ey)));', ...
     'z = est.p_WB(3);', ...
     'conf = map.confidence;', ...
     'dist = norm(est.p_WB(1:2) - P.goal(1:2));', ...
     'healthy = double(diag.healthy);', ...
     'dApp = norm(est.p_WB(1:2) - P.approach(1:2));', ...
     'dRet = norm(est.p_WB(1:2) - P.return_goal(1:2));', ...
     'seen = double(obj.seen(1));', ...
     'grip = est.gripper_q;', ...
     'lift = est.p_tcp(3) - obj.p(3, 1);', ...
     'stairs = double(st.detected);', ...
     'tol = P.goal_tol; still = all(est.contact);', ...
     'if P.learned > 0.5, tol = P.goal_tol_learned; still = norm(est.v_WB(1:2)) < P.v_learned && nnz(est.contact) >= 3; end', ...
     'atTop = double(still && norm(est.p_WB(1:2) - P.goal_top(1:2)) < tol);', ...
     'atBot = double(still && norm(est.p_WB(1:2) - P.goal_bottom(1:2)) < tol);', ...
     'vHand = norm(est.twist_tcp(1:3));', ...
     'onFeet = double(all(est.contact));', ...
     'held = double(est.held_object == ObjectId.CUP);', ...
     'hasPad = double(est.held_object ~= ObjectId.NONE && est.p_tcp(3) > P.pad_up);     % weighed after the lift (heldCup)'}, ...
    {'est', 'Bus: RobotStateBus'; 'map', 'Bus: ElevationMapBus'; 'diag', 'Bus: ControlDiagBus'; 'obj', 'Bus: ObjectPosesBus'; 'st', 'Bus: StairModelBus'; 'track', 'boolean'}, 'TS_PLAN', {'P'});
src = {'est', 'map', 'diag', 'objects', 'stairs', 'ball'};
for i = 1:6
    s = [src{i} '/1'];
    if ~strcmp(get_param(ports.in.(src{i}), 'SampleTime'), 'TS_PLAN')
        p = get_param(ports.in.(src{i}), 'Position');
        add_block('simulink/Signal Attributes/Rate Transition', [mdl '/rt_' src{i}], ...
            'Position', [200 p(2) - 5 230 p(2) + 20], 'OutPortSampleTime', 'TS_PLAN');
        add_line(mdl, s, ['rt_' src{i} '/1']);
        s = ['rt_' src{i} '/1'];
    end
    if strcmp(src{i}, 'ball')
        % one step late: perception reads which tool the mission holds, so the ball straight into
        % the chart would close an algebraic loop
        add_block('simulink/Signal Routing/Bus Selector', [mdl '/ball_sel'], 'Position', [240 300 245 320], 'OutputSignals', 'tracking,p');
        addMatlabFunction(mdl, 'BallMoving', [248 340 253 360], ...   % a ball lying at the net is still tracked: it does not keep the game going
            {'function on = fcn(tracking, p)', ...
             'persistent q', ...
             'if isempty(q), q = zeros(3, 1); end', ...
             '[on, q] = ballMoving(q, tracking, p, P.d_ball);'}, {'tracking', 'boolean'}, 'TS_PLAN', {'P'});
        add_block('simulink/Discrete/Unit Delay', [mdl '/ball_seen'], 'Position', [255 300 280 320], 'SampleTime', 'TS_PLAN', 'InitialCondition', 'false');
        add_line(mdl, s, 'ball_sel/1');
        add_line(mdl, 'ball_sel/1', 'BallMoving/1');
        add_line(mdl, 'ball_sel/2', 'BallMoving/2');
        add_line(mdl, 'BallMoving/1', 'ball_seen/1');
        s = 'ball_seen/1';
    end
    add_line(mdl, s, sprintf('Inputs/%d', i));
end
% --- the chart ---------------------------------------------------------------
add_block('sflib/Chart', [mdl '/MissionChart'], 'Position', [500 40 660 200]);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', [mdl '/MissionChart']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = 'TS_PLAN';
names = {'z', 'conf', 'dist', 'healthy', 'dApp', 'seen', 'grip', 'lift', 'stairs', 'atTop', 'atBot', 'vHand', 'onFeet', 'held', 'dRet', 'dPlay', 'ePlay', 'noBall', 'hasPad'};
for i = 1:numel(names)
    d = Stateflow.Data(ch); d.Name = names{i}; d.Scope = 'Input';
end
d = Stateflow.Data(ch); d.Name = 'mode'; d.Scope = 'Output';
d.DataType = 'Enum: MissionMode'; d.Props.InitialValue = 'MissionMode.STAND';
d = Stateflow.Data(ch); d.Name = 'nSwitch'; d.Scope = 'Output'; d.Props.InitialValue = '0';
d = Stateflow.Data(ch); d.Name = 'carry'; d.Scope = 'Output'; d.Props.InitialValue = '0';   % the cup is in the hand (from CLIMB on)
d = Stateflow.Data(ch); d.Name = 'P'; d.Scope = 'Parameter'; d.Tunable = true;   % non-tunable struct parameters cannot be code-generated
d = Stateflow.Data(ch); d.Name = 'stop'; d.Scope = 'Output'; d.Props.InitialValue = '0';    % emergency stop
st = struct();
spec = {'STAND', 'mode = MissionMode.STAND;', [40 40]
        'SCAN',  'mode = MissionMode.SCAN;', [210 40]
        'WALK',  'mode = MissionMode.WALK;', [380 40]
        'DONE',  'mode = MissionMode.DONE;', [890 40]
        'FAILED', 'mode = MissionMode.FAILED; stop = 1;', [550 360]
        'NO_CUP', 'mode = MissionMode.FAILED;', [380 360]
        'APPROACH_PEDESTAL', 'mode = MissionMode.APPROACH_PEDESTAL;', [210 200]
        'PICK_CUP', 'mode = MissionMode.PICK_CUP;', [380 200]
        'CLIMB', 'mode = MissionMode.CLIMB; carry = 1;', [550 200]
        'AT_TOP', 'mode = MissionMode.STAND; carry = 1;', [720 200]
        'DESCEND', 'mode = MissionMode.DESCEND;', [890 200]
        'RETURN_CUP', 'mode = MissionMode.APPROACH_PEDESTAL; carry = 1;', [1060 200]
        'PLACE', 'mode = MissionMode.PLACE; carry = -1;', [1060 40]
        'PICK_PADDLE', 'mode = MissionMode.PICK_PADDLE; carry = -2;', [1230 40]
        'TO_TABLE', 'mode = MissionMode.WALK;', [1400 40]
        'PLAY', 'mode = MissionMode.TABLE_TENNIS; carry = -3;', [1400 200]};
for k = 1:size(spec, 1)
    s = Stateflow.State(ch);
    s.Name = spec{k, 1};
    s.LabelString = sprintf('%s\nentry: %s nSwitch = nSwitch + 1;', spec{k, 1}, spec{k, 2});
    s.Position = [spec{k, 3}, 150, 80];
    st.(spec{k, 1}) = s;
end
t = Stateflow.Transition(ch); t.Destination = st.STAND; t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 30]; t.MidPoint = t.DestinationEndpoint - [0 15];
t.LabelString = '[P.start_at_top < 0.5]';
t = Stateflow.Transition(ch); t.Destination = st.AT_TOP; t.DestinationOClock = 0;      % test of the part after the climb only
t.SourceEndpoint = t.DestinationEndpoint - [0 30]; t.MidPoint = t.DestinationEndpoint - [0 15];
t.LabelString = '[P.start_at_top > 0.5]';
scanDone = '(after(P.t_scan_min, sec) && (conf >= P.map_conf_ok || after(P.t_scan_max, sec)))';
tr = {'STAND', 'PICK_PADDLE', '[P.start_at_paddle > 0.5 && after(P.t_stand, sec) && z > P.h_ok]'
      'STAND', 'SCAN', '[after(P.t_stand, sec) && z > P.h_ok]'
      'SCAN',  'APPROACH_PEDESTAL', ['[stairs > 0.5 && ' scanDone ']']
      'SCAN',  'WALK', ['[' scanDone ']']
      'WALK',  'DONE', '[dist < P.goal_tol]'
      'WALK',  'FAILED', '[healthy < 0.5]'
      'APPROACH_PEDESTAL', 'PICK_CUP', '[dApp < P.approach_tol && after(P.t_settle, sec)]'
      'APPROACH_PEDESTAL', 'FAILED', '[healthy < 0.5]'
      'PICK_CUP', 'RETURN_CUP', '[P.no_climb > 0.5 && grip < P.grip_closed && lift > P.lift_ok && vHand < P.v_still && held > 0.5 && after(P.t_pick_min, sec)]'
      'PICK_CUP', 'CLIMB', '[grip < P.grip_closed && lift > P.lift_ok && vHand < P.v_still && held > 0.5 && after(P.t_pick_min, sec)]'      % held: the arm torques show the cup (heldCup). Seed 20 once climbed without it
      'PICK_CUP', 'FAILED', '[healthy < 0.5]'
      'PICK_CUP', 'NO_CUP', '[after(P.t_pick_max, sec)]'                % no cup in the hand: stay standing, no emergency
      'NO_CUP', 'FAILED', '[healthy < 0.5]'
      'CLIMB', 'AT_TOP', '[atTop > 0.5]'      % not in the middle of a step: its landing counted as a torque jump of the switch (26 %, EKF seed 8)
      'CLIMB', 'FAILED', '[healthy < 0.5]'
      'AT_TOP', 'DESCEND', '[after(P.t_top, sec)]'
      'AT_TOP', 'FAILED', '[healthy < 0.5]'
      'DESCEND', 'RETURN_CUP', '[P.place_cup > 0.5 && atBot > 0.5]'
      'DESCEND', 'DONE', '[atBot > 0.5]'
      'DESCEND', 'FAILED', '[healthy < 0.5]'
      'RETURN_CUP', 'PLACE', '[dRet < P.return_tol && onFeet > 0.5 && after(P.t_settle, sec)]'
      'RETURN_CUP', 'FAILED', '[healthy < 0.5]'
      'PLACE', 'PICK_PADDLE', '[P.game > 0.5 && grip > P.grip_open && after(P.t_place_min, sec)]'
      'PICK_PADDLE', 'TO_TABLE', '[grip < P.grip_closed && hasPad > 0.5 && vHand < P.v_still && after(P.t_paddle_min, sec)]'
      'PICK_PADDLE', 'DONE', '[after(P.t_paddle_max, sec)]'
      'PICK_PADDLE', 'FAILED', '[healthy < 0.5]'
      'TO_TABLE', 'PLAY', '[dPlay < P.play_tol && ePlay < P.play_yaw && onFeet > 0.5 && after(P.t_settle, sec)]'
      'TO_TABLE', 'FAILED', '[healthy < 0.5]'
      'PLAY', 'DONE', '[noBall > P.t_no_ball && after(P.t_game_min, sec)]'
      'PLAY', 'FAILED', '[healthy < 0.5]'
      'PLACE', 'DONE', '[grip > P.grip_open && after(P.t_place_min, sec)]'      % the hand never got there: it stays, holding the cup
      'PLACE', 'FAILED', '[healthy < 0.5]'};
for k = 1:size(tr, 1)
    t = Stateflow.Transition(ch);
    t.Source = st.(tr{k, 1});
    t.Destination = st.(tr{k, 2});
    t.LabelString = tr{k, 3};
end
for i = 1:numel(names)
    add_line(mdl, sprintf('Inputs/%d', i), sprintf('MissionChart/%d', i));
end
% --- mode -> MissionCmdBus -----------------------------------------------------
addMatlabFunction(mdl, 'Command', [720 40 840 120], ...
    {'function m = fcn(mode, nSwitch, carry, stop)', 'm = missionCmd(mode, nSwitch, P, carry, stop);'}, ...
    {'mode', 'Enum: MissionMode'; 'm', 'Bus: MissionCmdBus'}, 'TS_PLAN', {'P'});
add_line(mdl, 'MissionChart/1', 'Command/1');
add_line(mdl, 'MissionChart/2', 'Command/2');
add_line(mdl, 'MissionChart/3', 'Command/3');
add_line(mdl, 'MissionChart/4', 'Command/4');
add_line(mdl, 'Command/1', 'mission/1');
delete_block([mdl '/clock']);
names = fieldnames(ports.in);
for i = 1:numel(names)
    if ~any(strcmp(names{i}, src))
        p = get_param(ports.in.(names{i}), 'Position');
        add_block('simulink/Sinks/Terminator', [mdl '/term_' names{i}], 'Position', [120 p(2) 140 p(2) + 14]);
        add_line(mdl, [names{i} '/1'], ['term_' names{i} '/1']);
    end
end
hws = get_param(mdl, 'ModelWorkspace');
hws.DataSource = 'MATLAB Code';
hws.MATLABCode = 'P = missionParams();';
reload(hws);
set_param(mdl, 'Description', 'Mission chart (scan, pick-up, climb with the cup). Generated by tools/mission/buildMission.m.');
save_system(mdl, file);
close_system(mdl, 0);
fprintf('buildMission: wrote %s\n', file);
end