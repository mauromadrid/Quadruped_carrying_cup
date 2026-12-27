function P = missionParams()
%MISSIONPARAMS Parameters of the Mission chart (buildMission.m).
%   No stairs found by the scan: STAND -> SCAN -> WALK to P.goal -> DONE.
%   Stairs found (the mission course): STAND -> SCAN -> APPROACH_PEDESTAL (walk
%   to P.approach) -> PICK_CUP (arm task GRASP) -> CLIMB with the cup to
%   P.goal_top -> AT_TOP (stand; the fun task goes here) -> DESCEND backward with
%   the cup to P.goal_bottom -> DONE.
%   The course is the NOMINAL one from defaultParams (p.mission): Mission
%   never reads the scenario; the cup is found by the wrist camera.
p = defaultParams();
P.goal = [2; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, walk goal (no stairs)
P.goal_top = [3.0; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, the climb's goal past the top landing's edge (as stairCupRun 'up')
P.goal_bottom = [0.3; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, the descent's goal on the floor (as stairCupRun 'downback'), yaw 0: backward
P.t_top = 2.0;                                   % s, standing on the top landing before going down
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
P.v_still = 0.03;                                % m/s, and at rest: handed over at 0.16 m/s, the carry path stopped the hand in 20 ms (spill margin 0.13, arm torque jump 31 %)
P.t_pick_min = 3.0;                              % s
P.t_pick_max = 50.0;                             % s, pick-up timeout (FAILED): three tries of about 11 s each
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl = Simulink.Bus.createMATLABStruct('MissionCmdBus', [], [1 1], dd);
end