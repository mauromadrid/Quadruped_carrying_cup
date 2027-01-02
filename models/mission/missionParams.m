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
P.approach = [-0.02; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, where the robot stands to pick the cup (it stops 6 to 7 cm before). At 0.1 the pose before
                                                 % the grip was out of reach (joint 4): the hand hung 0.4 m behind its path, then swept 10 cm too low and the gripper cut into the pedestal
P.approach_tol = 0.06;                           % m
P.t_settle = 2.0;                                % s, at least this long in APPROACH (the body comes to rest)
P.grip_closed = p.cup.grip_closed;               % rad, gripper closed on the cup
P.lift_ok = 0.30;                                % m, hand this far above the grip point: lifted and nearly at the carry position (graspPlan phase 5)
P.v_still = 0.03;                                % m/s, and at rest: handed over at 0.16 m/s, the carry path stopped the hand in 20 ms (spill margin 0.13, arm torque jump 31 %)
% putting the cup back (placePlan)
P.learned = 0;                                   % 1: up and down the stairs with controller L's policy (set by makeSimInput)
P.goal_tol_learned = 0.30;                       % m, that policy stops 15 to 25 cm past the goal
P.v_learned = 0.05;                              % m/s, and stands still before the next task
P.start_at_top = 0;                              % 1: short test, starts on the top landing with the cup in the hand (cfg.missionStart 'TOP')
P.start_at_paddle = 0;                           % 1: short test, only the paddle's pick-up (cfg.missionStart 'PADDLE')
P.place_cup = 1;                                 % 1: after the descent back to the pedestal and put the cup down; 0: DONE at the bottom with it
P.no_climb = 0;                                  % 1: test course, from the pick-up straight to putting it back
P.game = 1;                                      % 1: then the paddle and table tennis; 0: DONE with the cup put back
P.t_paddle_min = 13.0;                           % s, graspPlan's moves to the paddle and back
P.t_paddle_max = 50.0;                           % s, no paddle after three tries: DONE without a game
P.pad_up = p.paddle.stand(3) + 0.15;             % m, hand this high with the paddle: past the lift, on its way from the stand
P.play = [p.table.frame(1); p.table.frame(2); p.robot.base_height_stand; p.table.frame(3)];   % [x y z yaw] W, where the robot stands to play (back to the stairs)
P.play_tol = 0.05;                               % m
P.play_yaw = 0.05;                               % rad
P.zone = 0; P.aim = [2.055; 0];                   % where returned balls shall land: 0 middle, 1 left, 2 right, 3 at P.aim (m behind the near edge, m left of the centre line)
P.t_game_min = 12.0;                             % s, at least this long at the table
P.t_no_ball = 6.0;                               % s without a ball in sight: the game is over
P.d_ball = 1.0;                                  % m, a tracked ball that moves less than this lies still and no longer counts (ballMoving)
P.t_place_min = 12.0;                            % s, placePlan's moves
P.return_goal = [-0.12; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, where the robot stands to put it down: at 0.16 (coming from the stairs) joint 4
                                                 % met its stop 7 cm above the spot; here 0.17 rad or more is left for every pedestal of set R
P.return_tol = 0.04;                             % m
P.grip_open = 0.5;                               % rad
P.t_pick_min = 3.0;                              % s
P.t_pick_max = 50.0;                             % s, pick-up timeout (FAILED): three tries of about 11 s each
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl = Simulink.Bus.createMATLABStruct('MissionCmdBus', [], [1 1], dd);
end