function R = ekfReplay(run, seeds, opts)
%EKFREPLAY Run the base EKF offline on a logged run, once per noise seed.
%   R = ekfReplay(run, seeds) takes run (metrics.loadRun) with the logged
%   SensorBus (run.sensors, noise-free) and ground truth (run.gt), adds the
%   plant's sensor noise (sensorNoise.m) with each seed (seed 0: no noise),
%   runs ekfStep over every sample and compares with ground truth. The noise
%   biases are known here, so their errors enter the NEES too.
%   Error state kept (15): [dp(3) dv(3) dth(3) dba(3) dbg(3)], IMU frame
%   states, dth = Log(C_true C_est') in W, as in the filter.
%   R.t (K x 1, every opts.dec samples), R.err K x 15 x M, R.P K x 15 x 15 x M,
%   R.nis K x 4 x M (per-foot normalised innovation, NaN when not in contact),
%   R.est{j} RobotStateBus arrays at R.t (for metrics.stateError), R.gt the
%   matching ground truth, R.seeds.
%   opts.E estimationParams() by default; opts.pose0 start pose [x y z yaw]
%   (default: ground-truth start, ground at z = 0); opts.dec (default 5).
arguments
    run struct
    seeds (1,:) double = 1
    opts.E struct = estimationParams()
    opts.pose0 (1,:) double = []
    opts.dec (1,1) double = 5
    opts.noise struct = struct()
    opts.Filter (1,:) char {mustBeMember(opts.Filter, {'ekf', 'iekf'})} = 'ekf'
end
E = opts.E;
p = defaultParams();
N = p.sensors.noise;
if ~isempty(fieldnames(opts.noise)), N = opts.noise; end
S = run.sensors;
G = run.gt.state;
t = S.t;
nT = numel(t);
gtIdx = interp1(run.gt.t, 1:numel(run.gt.t), t, 'nearest', 'extrap');
pose0 = opts.pose0;
if isempty(pose0)
    q0 = G.q_WB(gtIdx(1), :);
    pose0 = [G.p_WB(gtIdx(1), 1:2), 0, atan2(2 * (q0(1) * q0(4) + q0(2) * q0(3)), 1 - 2 * (q0(3)^2 + q0(4)^2))];
end
keep = 1:opts.dec:nT;
K = numel(keep);
M = numel(seeds);
R.t = t(keep);
R.err = zeros(K, 15, M);
R.P = zeros(K, 15, 15, M);
R.nis = nan(K, 4, M);
R.est = cell(1, M);
R.seeds = seeds;
idx = [1:9 22:27];
names = {'p_WB', 'q_WB', 'v_WB', 'w_B', 'contact', 'P_base_diag'};
tpl = Simulink.Bus.createMATLABStruct('SensorBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));
f = fieldnames(tpl);
for j = 1:M
    n = sensorNoiseInit(seeds(j), N);
    x = ekfState0();
    est = struct();
    for c = 1:numel(names), est.(names{c}) = []; end
    kk = 0;
    for k = 1:nT
        s = tpl;
        for c = 1:numel(f)
            if isfield(S, f{c}), s.(f{c}) = reshape(S.(f{c})(k, :), size(tpl.(f{c}))); end
        end
        if seeds(j) > 0
            [s, n] = sensorNoise(s, n, N, E.dt);
        end
        if strcmp(opts.Filter, 'iekf')
            [x, e, d] = iekfStep(x, s, pose0, E);
        else
            [x, e, d] = ekfStep(x, s, pose0, E);
        end
        if mod(k - 1, opts.dec) == 0
            kk = kk + 1;
            g = gtIdx(k);
            Ct = quatR(G.q_WB(g, :));
            pI = G.p_WB(g, :)' + Ct * E.p_BI;
            vI = G.v_WB(g, :)' + Ct * cross(G.w_B(g, :)', E.p_BI);
            dx = [pI - x.p; vI - x.v; logSO3(Ct * x.C'); n.ba - x.ba; n.bg - x.bg];
            if seeds(j) == 0, dx(10:15) = -[x.ba; x.bg]; end
            R.err(kk, :, j) = dx';
            Pk = x.P;
            if strcmp(opts.Filter, 'iekf') && x.init
                T = iekfToEkf(x);
                Pk = T * x.P * T';
            end
            R.P(kk, :, :, j) = Pk(idx, idx);
            nis = d.nis; nis(~d.contact) = NaN;
            R.nis(kk, :, j) = nis';
            for c = 1:numel(names), est.(names{c})(kk, :) = e.(names{c})(:)'; end
        end
    end
    est.t = R.t;
    R.est{j} = est;
end
R.gt = struct('t', R.t, 'p_WB', G.p_WB(gtIdx(keep), :), 'q_WB', G.q_WB(gtIdx(keep), :), ...
    'v_WB', G.v_WB(gtIdx(keep), :), 'contact', G.contact(gtIdx(keep), :));
end

function R = quatR(q)
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end

function th = logSO3(R)
c = max(min((trace(R) - 1) / 2, 1), -1);
a = acos(c);
v = [R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)];
if a < 1e-8
    th = 0.5 * v;
else
    th = a / (2 * sin(a)) * v;
end
end
