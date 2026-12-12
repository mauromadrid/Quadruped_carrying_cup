function m = missionCmd(mode, nSwitch, P)
%MISSIONCMD MissionCmdBus for the mode chosen by the Mission chart.
%#codegen
m = P.tpl;
m.mode = mode;
m.gait = GaitType.STAND;
if mode == MissionMode.WALK
    if P.walk_gait == 2
        m.gait = GaitType.CRAWL;
    else
        m.gait = GaitType.TROT;
    end
end
m.weight_set = TaskWeightSet.DEFAULT;
if mode == MissionMode.SCAN
    m.weight_set = TaskWeightSet.SCAN;
end
m.goal_pose = P.goal;
m.speed_scale = 1;
m.ee_task = EeTask.POSTURE;
m.scan_request = mode == MissionMode.SCAN;
m.map_freeze = mode == MissionMode.WALK || mode == MissionMode.DONE;
m.blend_time = 0.5;
m.switch_count = int32(nSwitch);
m.estop = mode == MissionMode.FAILED;
end