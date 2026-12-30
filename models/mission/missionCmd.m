function m = missionCmd(mode, nSwitch, P, carry, stop)
%MISSIONCMD MissionCmdBus for the mode chosen by the Mission chart.
%   WALK: P.walk_gait to P.goal. APPROACH_PEDESTAL: crawl to P.approach.
%   PICK_CUP: stand, arm task GRASP on the cup (the arm plan closes the
%   gripper, graspPlan). CLIMB: crawl to P.goal_top carrying the cup (CARRY_CUP).
%   STAND with the cup in the hand (chart state AT_TOP): stand on the top landing.
%   APPROACH_PEDESTAL with carry: back to the pedestal with the cup. PLACE: stand
%   there and put it down (placePlan); carry -1 from then on: DONE stands there, arm folded.
%   PICK_PADDLE (carry -2): the paddle from its stand (graspPlan to a known place).
%   WALK with the paddle: trot turn to P.play, the place at the table; TABLE_TENNIS
%   (carry -3): stand there and return the balls (returnPlan).
%   DESCEND: crawl backward (still facing up the stairs) to P.goal_bottom.
%   FAILED: emergency stop only with stop (controller unhealthy); else, no cup
%   to be had, the robot folds the arm and stays standing where it is.
%   P.learned: with gait LEARNED from CLIMB to DESCEND, controller L's policy walks.
%   carry: the cup is in the hand (from CLIMB on): CARRY_CUP also once DONE.
%#codegen
if nargin < 4, carry = 0; end
if nargin < 5, stop = double(mode == MissionMode.FAILED); end
m = P.tpl;
m.mode = mode;
m.gait = GaitType.STAND;
m.goal_pose = P.goal;
if mode == MissionMode.WALK && carry < -1.5            % turn to the table: short steps
    m.gait = GaitType.TROT;
    m.goal_pose = P.play;
elseif mode == MissionMode.TABLE_TENNIS || (mode == MissionMode.DONE && carry < -2.5)
    m.goal_pose = P.play;
elseif mode == MissionMode.WALK
    if P.walk_gait == 2
        m.gait = GaitType.CRAWL;
    else
        m.gait = GaitType.TROT;
    end
elseif mode == MissionMode.APPROACH_PEDESTAL
    m.gait = GaitType.CRAWL;
    m.goal_pose = P.approach;
    if carry > 0.5, m.goal_pose = P.return_goal; end
elseif mode == MissionMode.PLACE || mode == MissionMode.PICK_PADDLE || (mode == MissionMode.DONE && carry < -0.5)
    m.goal_pose = P.return_goal;
elseif mode == MissionMode.PICK_CUP || (mode == MissionMode.FAILED && stop < 0.5)
    m.goal_pose = P.approach;
elseif mode == MissionMode.CLIMB
    m.gait = GaitType.CRAWL;
    m.goal_pose = P.goal_top;
elseif mode == MissionMode.DESCEND
    m.gait = GaitType.CRAWL;
    m.goal_pose = P.goal_bottom;
elseif mode == MissionMode.STAND && carry > 0.5
    m.goal_pose = P.goal_top;
elseif mode == MissionMode.DONE && carry > 0.5
    m.goal_pose = P.goal_bottom;
end
if P.learned > 0.5 && carry > 0.5 && (mode == MissionMode.CLIMB || mode == MissionMode.STAND || mode == MissionMode.DESCEND)
    m.gait = GaitType.LEARNED;                         % the stairs with controller L
end
m.weight_set = TaskWeightSet.DEFAULT;
if mode == MissionMode.SCAN
    m.weight_set = TaskWeightSet.SCAN;
end
m.speed_scale = 1;
m.ee_task = EeTask.POSTURE;
if mode == MissionMode.PICK_CUP || mode == MissionMode.PLACE       % PLACE: placePlan opens the gripper
    m.ee_task = EeTask.GRASP;
    m.grasp_target = ObjectId.CUP;
elseif mode == MissionMode.PICK_PADDLE
    m.ee_task = EeTask.GRASP;
elseif mode == MissionMode.TABLE_TENNIS
    m.ee_task = EeTask.STRIKE;
    m.strike_enable = true;
    m.target_zone = int32(P.zone); m.aim_point = P.aim(:);
elseif carry > 0.5 && mode ~= MissionMode.FAILED
    m.ee_task = EeTask.CARRY_CUP;
end
if carry < -1.5, m.grasp_target = ObjectId.PADDLE; end          % from the paddle's pick-up on
m.gripper_close = carry > 0.5 || (carry < -1.5 && mode ~= MissionMode.PICK_PADDLE);
m.scan_request = mode == MissionMode.SCAN;
m.map_freeze = mode == MissionMode.WALK || mode == MissionMode.DONE;
m.blend_time = 0.5;
m.switch_count = int32(nSwitch);
m.estop = stop > 0.5;
end