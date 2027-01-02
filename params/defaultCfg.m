function cfg = defaultCfg()
%DEFAULTCFG Run configuration: variant choices and scenario selection.
%   Variant labels per slot of b2z1_top.slx (see interfaces/portSpec.m):
%     cfg.testInputs  'STUB' | 'REAL'
%     cfg.plant       'STUB' | 'SIM'
%     cfg.stateSource 'GT'   | 'EKF'
%     cfg.perception  'STUB' | 'REAL'
%     cfg.mission     'STUB' | 'REAL'
%     cfg.planning    'STUB' | 'REAL'
%     cfg.rl          'OFF'  | 'POLICY'
%     cfg.controller  'STUB' | 'D' | 'W' | 'L' (L: legs learned in MuJoCo, rlLegs.m)
%   Benchmark controllers: D = controller D + rl OFF, W = controller W +
%   rl OFF, W+RL = controller W + rl POLICY.
cfg.testInputs  = 'STUB';
cfg.plant       = 'STUB';
cfg.stateSource = 'GT';
cfg.perception  = 'STUB';
cfg.mission     = 'STUB';
cfg.missionStart = 'STAND';   % 'TOP': the mission starts on the top landing with the cup (short test of the way down and after); 'PADDLE': at the paddle's pick-up
cfg.planning    = 'STUB';
cfg.rl          = 'OFF';
cfg.controller  = 'STUB';

cfg.noise    = false;      % sensor noise (set R)
cfg.env      = 'FLAT';     % FLAT | S17 | S20 | MISSION
cfg.cupHeld  = false;      % cup with water in the gripper (plant SIM)
cfg.cupPick  = false;      % cup on the pedestal, picked up during the run (CUP-08; plant SIM, not with cupHeld)
cfg.paddleHeld = false;    % fun task: paddle in the gripper (plant SIM, not with the cup)
cfg.paddleSlip = 0;        % the handle slips out of the first closings of the gripper (test of the second try)
cfg.ballDrop = Inf;        % s, fun task: time the ball is dropped over the paddle (Inf: no ball)
cfg.estErr = [0 0 0 0];     % [x y z yaw] m, rad: error of the pose the EKF starts from, as after a long walk
cfg.launch = struct('n', 0, 't0', 2.5, 'dt', 2.0, 'speed', [4 6], 'side', 0.10, 'height', 0.10, 'from', 0, 'spin', [0 0 0]);   % fun task: balls from the launcher (0: no table), first at t0, every dt (s), speed range (m/s), aim spread +- (m)
cfg.plantMode = 'Accelerator';   % compiled plant, about 4x faster (first build 5 min); 'Normal' to debug inside the plant (no 3-D animation either way: Multibody Explorer does not support referenced models)
cfg.stopOnFall = true;     % end the run at the first fall (plant SIM); false to watch it
cfg.seed     = 0;          % 0 nominal (set N), 1..20 randomised (set R), see makeScenario
cfg.scenario = struct();   % ScenarioBus fields to override, e.g. struct('mu', 0.4)
cfg.push = zeros(0, 8);     % pushes on the trunk, one per row: [t_start duration fx fy fz mx my mz] (s, N, Nm, world axes; uses test inputs REAL)
cfg.stopTime = 1;          % s
end
