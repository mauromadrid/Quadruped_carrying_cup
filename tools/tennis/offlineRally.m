function [r, run, info] = offlineRally(n, seed, opts)
%OFFLINERALLY Table tennis returns without Simulink: planner, ball EKF and swing
%   reference in a loop with the ball model, the robot standing still and the
%   arm following its reference exactly (opts.Lag s behind it). About 3 s per
%   ball. For choosing planner settings; the real check is returnRun.
%   r = metrics.ballReturns; info: per ball [number, hit
%   off the blade centre (m), peak joint speed up to the hit (rad/s), hit time
%   error (s), ball speed after it]; the peak over everything is printed too.
arguments
    n (1,1) double = 10
    seed (1,1) double = 0
    opts.Lag (1,1) double = 0
    opts.Frame (1,3) double = [0 0 0]     % [x y yaw] W: table and robot moved there together
    opts.Zone (1,1) double = 0
    opts.Aim (1,2) double = [2.055 0]     % Zone 3: aim here, [m behind the near edge, m left of the centre line]
    opts.Fit (1,1) logical = true         % spin from the fit to all points (spinFit); false: the network alone
    opts.Ideal (1,1) logical = false      % ball state from the truth instead of the EKF
    opts.Ret struct = struct()            % planningParams().ret fields to change
    opts.Speed (1,2) double = [4 6]       % m/s, launcher
    opts.Side (1,1) double = 0.10         % m, ball lines +- to the side
    opts.Spin (1,3) double = [0 0 0]      % rad/s, spin of the balls +- about x y z of the play frame; the ball then flies and bounces with spin
    opts.Know (1,1) double = 2            % spin the robot uses: 0 none, 1 the true one, 2 the network's estimate
    opts.From (1,1) double = 0            % m, nozzle +- to the side
end
stubData('MissionCmdBus'); stubData('GroundTruthBus');
cfg = defaultCfg(); cfg.seed = seed; cfg.launch.n = n; cfg.launch.t0 = 1.5; cfg.launch.speed = opts.Speed; cfg.launch.side = opts.Side; cfg.launch.from = opts.From;
RT = plantRun(makeScenario(cfg)); p = defaultParams();
P = planningParams(); Pp = perceptionParams(); A = armTaskParams();
Pp.ball_ekf.fit.on = opts.Fit; f = fieldnames(opts.Ret); for k = 1:numel(f), P.ret.(f{k}) = opts.Ret.(f{k}); end
est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));
est.p_WB = [0; 0; 0.546]; est.q_WB = [1; 0; 0; 0]; est.held_object = ObjectId.PADDLE;
[Rf, f0] = playFrame(struct('frame', opts.Frame)); h = opts.Frame(3) / 2;
est.p_WB = f0 + Rf * est.p_WB; est.q_WB = [cos(h); 0; 0; sin(h)];
P.table.frame = opts.Frame; Pp.table.frame = opts.Frame; p.table.frame = opts.Frame;
[R0, f1] = playFrame(defaultParams().table); RT.launch_p = f0 + Rf * R0' * (RT.launch_p - f1); RT.launch_v = Rf * R0' * RT.launch_v;   % plantRun: default frame
G = p.table; G.on = true; G.z = G.h; S = P.ret; dt = 0.002;
rng(100 + seed);
sp = returnPlanInit(); sb = ballEkfInit(); sa = armTaskInit(); sw = sa.sw;
q = A.swing.q_ready; v = zeros(6, 1); lagN = round(opts.Lag / dt); hist = repmat([q; v], 1, lagN + 1);
ball = Pp.tpl.ball; ee = P.tpl.ee; ee.w_task = zeros(6, 1); ee.q = [1; 0; 0; 0];
pB0 = est.p_WB; pH = pB0; side = struct('goal', 0, 't_hit', 0); sp1 = 0; sv1 = 0; lean = 0; sh = [0; 0]; shv = [0; 0]; fore = struct('goal', 0, 'on', false); vall = 0; sp10 = p.ball.spin_on > 0; x = zeros(7 + 3 * sp10, 1); wt = zeros(3, 1); rs = RandStream('mt19937ar', 'Seed', 500 + seed); wl = opts.Spin(:) .* (2 * rand(rs, 3, n) - 1); werr = zeros(3, 0); Pp.ball_ekf.spin = sp10 && opts.Know == 2;  evl = 0; kl = 1; det = zeros(5, 0); vmax = 0;
N = round((cfg.launch.t0 + n * cfg.launch.dt) / dt);
run.gt = struct('t', zeros(N, 1), 'p_ball', zeros(N, 3), 'v_ball', zeros(N, 3), 'ball_event', zeros(N, 1));
Ne = 0; run.ee_ref = struct('t', zeros(0, 1), 'p', zeros(0, 3), 'q', zeros(0, 4), 't_hit', zeros(0, 1));
info = zeros(0, 5);
for k = 1:N
    t = (k - 1) * dt;
    qr = hist(1:6, 1); vr = hist(7:12, 1);
    sha = S.lean_w^2 * ([fore.goal; lean] - sh) - 2 * S.lean_w * shv; shv = shv + sha * dt; sh = sh + shv * dt;
    est.p_WB = pB0 + Rf * [sh; 0]; shv1 = shv + [0; sv1]; est.v_WB = Rf * [shv1; 0];
    [pc, Rc, J] = armFk(qr, S.tcp + S.offset); tw = J * vr;
    pc = Rf * pc; Rc = Rf * Rc; tw = [Rf * tw(1:3) + Rf * [shv1; 0]; Rf * tw(4:6)]; vmax = max(vmax, max(abs(vr))); vall = max(vall, max(abs(vr)));
    pad = struct('c', est.p_WB + pc, 'n', Rc(:, 3), 'v', tw(1:3), 'w', tw(4:6), 'radius', p.paddle.radius);
    if kl <= n && t >= RT.launch_t(kl), x = [RT.launch_p(:, kl); RT.launch_v(:, kl); 1]; if sp10, x = [x; Rf * wl(:, kl)]; end; evl = 1; kl = kl + 1; vmax = 0; end
    xo = x;
    [x, ev] = plantBall(x, dt, pad, p.ball, 0, G);
    if sp10, wt = x(8:10); end
    if ev == 1 && sp10, werr(:, end + 1) = ball.w(:) - xo(8:10); end %#ok<AGROW>
    m = [3 5 2 4]; if ev > 0, evl = m(ev); end
    if ev == 1, info(end + 1, :) = [kl - 1, norm(xo(1:3) - pad.c - p.ball.r * pad.n), vmax, t - ee.t_hit, x(4)]; end %#ok<AGROW>
    run.gt.t(k) = t; run.gt.p_ball(k, :) = x(1:3); run.gt.v_ball(k, :) = x(4:6); run.gt.ball_event(k) = evl;
    if mod(k - 1, 5) == 0                          % 100 Hz: camera (45 ms late) and ball EKF
        live = double(evl > 0 && evl ~= 5);
        [pcam, ok] = plantBallDetect(x(1:3), live, est.p_WB, Rf, p.sensors.stereo, randn(3, 1), rand);
        det(:, end + 1) = [t; pcam; ok]; %#ok<AGROW>
        j = find(det(1, :) <= t - p.sensors.stereo.ball_latency + 1e-9, 1, 'last');
        d = struct('t', 0, 'p_cam', zeros(3, 1), 'detected', false);
        if ~isempty(j), d = struct('t', det(1, j), 'p_cam', det(2:4, j), 'detected', det(5, j) > 0); end
        est.p_tcp = pad.c - pad.n * 0 - Rc * S.offset; est.q_tcp = rotm2q(Rc); est.twist_tcp = [tw(1:3) - cross(tw(4:6), Rc * S.offset); tw(4:6)];
        [sb, ball] = ballEkf(sb, t, d, est, Pp);
        if opts.Know == 1 && sp10, ball.w = wt; elseif opts.Know == 0, ball.w = zeros(3, 1); end
        if opts.Ideal, ball.tracking = live > 0; ball.p = x(1:3); ball.v = x(4:6); ball.w = wt; ball.P_diag = zeros(6, 1); end
    end
    if mod(k - 1, 10) == 0                         % 50 Hz: planner
        est.q(13:18) = qr; est.qd(13:18) = vr;
        side = returnSide(side, t, ball, pH, S, P.table, P.ball);          % side steps: the base follows its reference
        sv1 = stepMove(sv1, side.goal - sp1, S, 0.02, 1 + (side.goal == 0)); sp1 = sp1 + sv1 * 0.02; pB0 = pH + Rf * [0; sp1; 0]; pT = pH + Rf * [0; side.goal; 0];
        fore = returnFore(fore, ball, pT, S, P.table); pT = pT + Rf * [fore.goal; 0; 0];
        lean = returnLean(lean, ball, pT, S, P.table);      % the body shifts, critically damped as in planningStep
        eh = est; eh.p_WB = pT + Rf * [0; lean; 0];
        [ee, sp] = returnPlan(sp, t, ball, eh, opts.Zone, S, P.ball, P.table, opts.Aim);
        Ne = Ne + 1; run.ee_ref.t(Ne, 1) = t; run.ee_ref.p(Ne, :) = ee.p; run.ee_ref.q(Ne, :) = ee.q; run.ee_ref.t_hit(Ne, 1) = ee.t_hit;
    end
    [sw, q, v] = swingRef(sw, t, dt, ee, est, A.swing.q_ready, A);
    hist = [hist(:, 2:end), [q; v]];
end
r = metrics.ballReturns(run, 'CheckFall', false, 'Table', p.table);
fprintf('seed %d: %d of %d returned (%s)\n', seed, nnz(r.returned), r.n, strjoin(r.why, ' '));
if sp10, fprintf('  spin estimate at the hit off by (rms) %s rad/s\n', mat2str(round(sqrt(mean(werr.^2, 2))'))); end
fprintf('  FUN-05 100 ms ahead: median %.1f, max %.1f mm; hit off centre max %.1f mm; peak joint speed %.2f to the hit, %.2f overall; landing x %.2f..%.2f, y sd %.2f\n', ...
    1000 * median(r.err100, 'omitnan'), 1000 * max(r.err100), 1000 * max([info(:, 2); 0]), max([info(:, 3); 0]), vall, min(r.land(:, 1)), max(r.land(:, 1)), std(r.land(:, 2), 'omitnan'));
end

function q = rotm2q(R)
q = [1 + trace(R); R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)];
if q(1) < 0.05, a = rotm2quat(R); q = a(:); end
q = q / norm(q);
end
