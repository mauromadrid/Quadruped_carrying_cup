function m = missionCmd(mode, nSwitch, P, carry, stop)
%MISSIONCMD MissionCmdBus for the mode chosen by the Mission chart.
%   WALK: P.walk_gait to P.goal. APPROACH_PEDESTAL: crawl to P.approach.
%   PICK_CUP: stand, arm task GRASP on the cup (the arm plan closes the
%   gripper, graspPlan). CLIMB: crawl to P.goal_top carrying the cup (CARRY_CUP).
%   STAND with the cup in the hand (chart state AT_TOP): stand on the top landing.
%   DESCEND: crawl backward (still facing up the stairs) to P.goal_bottom.
%   FAILED: emergency stop only with stop (controller unhealthy); else, no cup
%   to be had, the robot folds the arm and stays standing where it is.
%   carry: the cup is in the hand (from CLIMB on): CARRY_CUP also once DONE.
%#codegen
if nargin < 4, carry = 0; end
if nargin < 5, stop = double(mode == MissionMode.FAILED); end
m = P.tpl;
m.mode = mode;
m.gait = GaitType.STAND;
m.goal_pose = P.goal;
if mode == MissionMode.WALK
    if P.walk_gait == 2
        m.gait = GaitType.CRAWL;
    else
        m.gait = GaitType.TROT;
    end
elseif mode == MissionMode.APPROACH_PEDESTAL
    m.gait = GaitType.CRAWL;
    m.goal_pose = P.approach;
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
m.weight_set = TaskWeightSet.DEFAULT;
if mode == MissionMode.SCAN
    m.weight_set = TaskWeightSet.SCAN;
end
m.speed_scale = 1;
m.ee_task = EeTask.POSTURE;
if mode == MissionMode.PICK_CUP
    m.ee_task = EeTask.GRASP;
    m.grasp_target = ObjectId.CUP;
elseif carry > 0.5 && mode ~= MissionMode.FAILED
    m.ee_task = EeTask.CARRY_CUP;
end
m.gripper_close = carry > 0.5;
m.scan_request = mode == MissionMode.SCAN;
m.map_freeze = mode == MissionMode.WALK || mode == MissionMode.DONE;
m.blend_time = 0.5;
m.switch_count = int32(nSwitch);
m.estop = stop > 0.5;
end