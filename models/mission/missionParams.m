function P = missionParams()
%MISSIONPARAMS Parameters of the Mission chart (G2: STAND -> SCAN -> WALK -> DONE).
p = defaultParams();
P.goal = [2; 0; p.robot.base_height_stand; 0];   % [x y z yaw] W, walk goal
P.walk_gait = 1;                                 % 1 TROT, 2 CRAWL
P.t_stand = 1.0;                                 % s, minimum time standing before the scan
P.h_ok = 0.50;                                   % m, base height that counts as standing
P.t_scan_min = 5.0;                              % s, minimum scan time = one body-yaw sweep (planningParams scan_T)
P.t_scan_max = 10.0;                             % s, scan timeout (SCN-03 limit)
P.map_conf_ok = 0.85;                            % map confidence (observed share of the 0.5-4 m ring, all cells) that ends the scan; offline S17 scan reaches 0.87 at 8 s
P.goal_tol = 0.10;                               % m
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl = Simulink.Bus.createMATLABStruct('MissionCmdBus', [], [1 1], dd);
end