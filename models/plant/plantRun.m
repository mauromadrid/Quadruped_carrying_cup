function RT = plantRun(scn, held, stopOnFall, fun, noise, pick)
%PLANTRUN Per-run values of the plant, from the run's ScenarioBus values.
%   RT = plantRun(scn, held) is passed to b2z1_plant as its model argument
%   RT, so a run can change terrain, friction, payload, start pose or cup
%   without recompiling. scn: struct from makeScenario, or an env name for
%   its nominal scenario. held: cup with water at the TCP.
%   Simscape parameters cannot follow a signal, so the plant takes these
%   values from RT and checks at run time that ScenarioBus agrees.
%   Everything else is fixed at compile time in plantParams.m.
arguments
    scn = 'FLAT'
    held (1,1) logical = false
    stopOnFall (1,1) logical = true   % end the run at the first fall (metrics.fallFlags)
    fun (1,1) struct = struct('paddle', false, 'ball_t0', Inf)   % fun task: paddle in the gripper, ball dropped at ball_t0 (s)
    noise (1,1) struct = struct('on', false, 'seed', 0)          % sensor noise (cfg.noise) and its seed (sensorNoise.m)
    pick (1,1) logical = false        % cup on the pedestal, picked up during the run (CUP-08)
end
if ~isstruct(scn)
    cfg = defaultCfg();
    cfg.env = char(scn);
    scn = makeScenario(cfg);
end
P = plantParams();
p = defaultParams();
RT.env = envGeometry(p.env.names{scn.env}, P.env_n_max, scn.riser_dh(:), scn.tread_dd(:));
for b = 1:size(RT.env.pos, 1)
    % One field per brick: Simscape run-time parameters cannot be indexed.
    RT.(sprintf('pos%d', b)) = RT.env.pos(b, :);
    RT.(sprintf('size%d', b)) = RT.env.size(b, :);
end
RT.mu = scn.mu;                                    % static = dynamic friction
RT.start_xyz = scn.start_pose(1:3)';               % ground point under base_link
RT.start_yaw = scn.start_pose(4);
RT.held = double(held);
RT.noise_on = double(noise.on);
RT.noise_seed = double(noise.seed);
RT.cup_mass = P.cup.mass * scn.payload_scale * RT.held;
RT.cup_com = P.cup.com' * RT.held;
RT.cup_moi = P.cup.moi * scn.payload_scale * RT.held;
% Pick-up: no mass at the TCP; the cup stands on the pedestal until the grasp
% latches, then its weight and inertia act on the hand (CupObject, cup_wrench).
RT.pick = double(pick && ~held);
RT.pick_mass = P.cup.mass * scn.payload_scale;
RT.ped = scn.pedestal_pose(:)';                    % [x y top_z yaw] W% Fun task: the paddle is the TCP payload (instead of the cup); the ball is
% dropped 0.45 m above the keep-up home blade centre (robot standing).
RT.paddle = double(fun.paddle && ~held);
RT.pad_slip = 0;                                   % closings the handle slips out of (plantPaddleObject)
if isfield(fun, 'slip'), RT.pad_slip = double(fun.slip); end
if RT.paddle > 0.5
    RT.cup_mass = P.paddle.mass;
    RT.cup_com = P.paddle.com;
    RT.cup_moi = P.paddle.moi;
end
A = armTaskParams();
c = cos(RT.start_yaw); s = sin(RT.start_yaw);
home = [c -s 0; s c 0; 0 0 1] * (A.tcp_home(:) + A.offset(:)) + [0; 0; p.robot.base_height_stand - 0.004];
RT.ball_t0 = min(fun.ball_t0, 1e9);
RT.ball_p0 = RT.start_xyz + home' + [0.02 -0.01 0.45];
% Launcher and table (FUN-02): the table stands only when balls are scheduled
RT.tab = [double(scn.launch_count > 0), RT.start_xyz(3) + p.table.h];      % [on, height of the top W]
[Rf, f0] = playFrame(p.table);
RT.launch_p = repmat(f0 + Rf * ([p.table.x0; p.table.y0; RT.tab(2)] + p.launcher.p(:)), 1, numel(scn.launch_t));
RT.launch_wait = double(pick);                      % mission: the schedule starts when the robot stands at the table (launcherReady)
RT.launch_t = 1e9 * ones(1, numel(scn.launch_t));
RT.launch_v = zeros(3, numel(scn.launch_t));
RT.launch_w = Rf * scn.launch_spin;
for k = 1:double(scn.launch_count)
    RT.launch_t(k) = scn.launch_t(k);
    RT.launch_p(:, k) = RT.launch_p(:, k) + Rf * [0; scn.launch_side(k); 0];
    RT.launch_v(:, k) = Rf * launchBall(scn.launch_speed(k), scn.launch_aim(:, k), p, scn.launch_side(k), scn.launch_spin(:, k));
end
RT.scn_key = scenarioKey(scn);
RT.stop_on_fall = double(stopOnFall);
RT.slope = p.env.slope(scn.env);
RT.fall_lim = [p.fall.max_roll, p.fall.max_pitch_from_slope, ...
    p.fall.min_height_ratio * p.robot.base_height_stand];
end