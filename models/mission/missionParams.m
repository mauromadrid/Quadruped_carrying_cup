function P = missionParams()
%MISSIONPARAMS Parameters of the Mission chart (buildMission.m).
%   No stairs found by the scan: STAND -> SCAN -> WALK to P.goal -> DONE.
%   Stairs found (the mission course): STAND -> SCAN -> APPROACH_PEDESTAL (walk
%   to P.approach) -> PICK_CUP (arm task GRASP) -> CLIMB with the cup to
%   P.goal_top -> DONE.
%   The course is the NOMINAL one from defaultParams (p.mission): Mission
%   never reads the scenario; the cup is found by the wrist camera.
p = defaultParams();
P.goal = [2; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, walk goal (no stairs)
P.goal_top = [3.0; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, the climb's goal past the top landing's edge (as stairCupRun 'up')
P.walk_gait = 1;                                 % 1 TROT, 2 CRAWL
P.t_stand = 1.0;                                 % s, minimum time standing before the scan
P.h_ok = 0.50;                                   % m, base height that counts as standing
P.t_scan_min = 5.0;                              % s, minimum scan time = one body-yaw sweep (planningParams scan_T)
P.t_scan_max = 10.0;                             % s, scan timeout (SCN-03 limit)
P.map_conf_ok = 0.85;                            % map confidence (observed share of the 0.5-4 m ring, all cells) that ends the scan; offline S17 scan reaches 0.87 at 8 s
P.goal_tol = 0.10;                               % m
% pick-up (CUP-08)
P.approach = [0.1; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, where the robot stands to pick the cup (nominal pedestal within reach)
P.approach_tol = 0.06;                           % m
P.t_settle = 2.0;                                % s, at least this long in APPROACH (the body comes to rest)
P.grip_closed = p.cup.grip_closed;               % rad, gripper closed on the cup
P.lift_ok = 0.30;                                % m, hand this far above the grip point: lifted and nearly at the carry position (graspPlan phase 5)
P.t_pick_min = 3.0;                              % s
P.t_pick_max = 30.0;                             % s, pick-up timeout (FAILED)
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl = Simulink.Bus.createMATLABStruct('MissionCmdBus', [], [1 1], dd);
end