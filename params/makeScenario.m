function scn = makeScenario(cfg)
%MAKESCENARIO ScenarioBus values of a run, from cfg.env, cfg.seed, cfg.scenario.
%   cfg.seed = 0      nominal conditions (set N, requirements 1.2)
%   cfg.seed = 1..20  randomised conditions (set R, requirements 1.3); the
%                     same seed always gives the same scenario
%   cfg.scenario      optional struct overriding single fields, e.g. mu
%   start_pose = [x y z yaw]: z is the ground height under the start.
arguments
    cfg (1,1) struct = defaultCfg()
end
p = defaultParams();
dd = Simulink.data.dictionary.open('interfaces.sldd');
scn = Simulink.Bus.createMATLABStruct('ScenarioBus', [], [1 1], dd);
scn.valid = true;
e = find(strcmp(p.env.names, cfg.env));
assert(~isempty(e), 'Unknown env %s', cfg.env);
scn.env = int32(e);
scn.seed = int32(cfg.seed);
scn.mu = 0.6;
scn.payload_scale = 1;
if cfg.seed > 0
    r = RandStream('mt19937ar', 'Seed', cfg.seed);
    u = @(n, a) a * (2 * rand(r, n, 1) - 1);        % uniform in [-a, a]
    scn.mu = 0.4 + 0.5 * rand(r);
    scn.riser_dh = u(numel(scn.riser_dh), 0.01);
    scn.tread_dd = u(numel(scn.tread_dd), 0.02);
    scn.payload_scale = 1 + u(1, 0.2);
    scn.start_pose([1 2 4]) = [u(2, 0.05); u(1, deg2rad(5))];
    pedXy = u(2, p.pedestal.rand_xy); pedYaw = u(1, p.pedestal.rand_yaw);   % drawn last: the earlier draws stay as they were
end
scn.pedestal_pose(:) = p.pedestal.pose;
if cfg.seed > 0
    scn.pedestal_pose([1 2 4]) = scn.pedestal_pose([1 2 4]) + [pedXy; pedYaw];
end
if isfield(cfg, 'launch') && cfg.launch.n > 0       % launcher schedule (FUN-02): own stream, the draws above stay as they were
    n = cfg.launch.n;
    assert(n <= numel(scn.launch_t), 'at most %d balls', numel(scn.launch_t));
    r = RandStream('mt19937ar', 'Seed', 1000 + cfg.seed);
    scn.launch_count = int32(n);
    scn.launch_t(1:n) = cfg.launch.t0 + cfg.launch.dt * (0:n - 1);
    scn.launch_speed(1:n) = cfg.launch.speed(1) + diff(cfg.launch.speed) * rand(r, 1, n);
    scn.launch_aim(:, 1:n) = [cfg.launch.side; cfg.launch.height] .* (2 * rand(r, 2, n) - 1);
    if isfield(cfg.launch, 'from'), scn.launch_side(1:n) = cfg.launch.from * (2 * rand(r, 1, n) - 1); end   % drawn last: the earlier draws stay as they were
    if isfield(cfg.launch, 'spin'), scn.launch_spin(:, 1:n) = cfg.launch.spin(:) .* (2 * rand(r, 3, n) - 1); end   % rad/s, +- about x y z of the play frame
end
if isfield(cfg, 'scenario')
    f = fieldnames(cfg.scenario);
    for k = 1:numel(f)
        assert(isfield(scn, f{k}), 'ScenarioBus has no field %s', f{k});
        scn.(f{k})(:) = cfg.scenario.(f{k});        % keeps type and size
    end
end
end