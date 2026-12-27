function R = ballReplay(run, seeds, opts)
%BALLREPLAY Replay a ball filter offline on a logged run's ground truth.
%   R = ballReplay(run, seeds) regenerates the body stereo detections from
%   run.gt (the plant's BallCam: plantBallDetect at TS_BALL with the capture
%   latency, one noise draw per seed) and runs the ball filter at TS_BALL as
%   Perception does, with the true base pose as RobotStateBus (StateSource
%   GT). For each seed j, at each filter step k:
%     R.err(k, :, j)    [p; v] true minus estimate at t (6)
%     R.P(k, :, :, j)   the filter's covariance at t (6 x 6)
%     R.valid(k, j)     ball.valid and the true ball in play
%     R.nis(k, j)       NIS of the detection used at step k (NaN if none)
%     R.event(k, j)     filter event (ballEkf d.event)
%     R.mode(k, j)      probability of the hit mode (IMM) or NaN
%     R.hit(k, j)       1 when the step's update predicted a paddle hit
%   R.t, R.tHit (true paddle hits), R.toHit(k) (time to the next true hit),
%   R.sinceHit(k) (time since the last true
%   hit, Inf before the first; the camera shows a hit S.ball_latency later).
%   opts.Filter 'ekf' (ballEkf) or 'ukf' (ballEkf with the unscented
%   prediction, ballPredictUT);
%   opts.P perceptionParams() override.
arguments
    run (1,1) struct
    seeds (1,:) double = 1
    opts.Filter (1,:) char {mustBeMember(opts.Filter, {'ekf', 'ukf'})} = 'ekf'
    opts.P struct = struct([])
    opts.Held (1,:) char = 'PADDLE'      % est.held_object (the paddle is held in the keep-up runs)
end
P = opts.P;
if isempty(P), P = perceptionParams(); end
P.ball_ekf.ut = strcmp(opts.Filter, 'ukf');
S = P.stereo;
g = run.gt;
tg = g.t(:);
dtb = 0.01;
t = (dtb * ceil(tg(1) / dtb):dtb:tg(end))';
K = numel(t);
ig = interp1(tg, (1:numel(tg))', t, 'nearest', 'extrap');
% true state at the filter steps
pB = g.state.p_WB(ig, :); qB = g.state.q_WB(ig, :);
pT = g.p_ball(ig, :); vT = g.v_ball(ig, :);
if isempty(g.ball_event)                 % older logs: in play while the ball moves
    liveF = vecnorm(g.v_ball, 2, 2) > 1e-9;
else
    liveF = g.ball_event(:) == BallEvent.LAUNCH | g.ball_event(:) == BallEvent.PADDLE;
end
live = liveF(ig);
% true hits (metrics.ballOutcome rule), on the full-rate log
vz = g.v_ball(:, 3);
jump = [false; diff(vz) > 0.5] & liveF;
R.tHit = tg(jump);
R.t = t;
R.sinceHit = inf(K, 1); R.toHit = inf(K, 1);
for k = 1:K
    h = R.tHit(R.tHit <= t(k) + 1e-9);
    if ~isempty(h), R.sinceHit(k) = t(k) - h(end); end
    h = R.tHit(R.tHit > t(k) + 1e-9);
    if ~isempty(h), R.toHit(k) = h(1) - t(k); end
end
est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], Simulink.data.dictionary.open('interfaces.sldd'));
est.held_object = ObjectId.(opts.Held);  % enum signals are not in older logs
fe = fieldnames(g.state);
M = numel(seeds);
R.err = nan(K, 6, M); R.P = nan(K, 6, 6, M);
R.valid = false(K, M); R.nis = nan(K, M); R.event = zeros(K, M); R.mode = nan(K, M); R.hit = zeros(K, M);
for j = 1:M
    rng(seeds(j));
    buf = zeros(5, 16);
    s = ballEkfInit();
    for k = 1:K
        % BallCam: capture now, output the newest capture older than the latency
        [pc, ok] = plantBallDetect(pT(k, :)', double(live(k)), pB(k, :)', quatToR(qB(k, :)'), S, randn(3, 1), rand);
        buf(:, 1:end - 1) = buf(:, 2:end);
        buf(:, end) = [t(k); pc; double(ok)];
        det = struct('t', 0, 'valid', false, 'p_cam', zeros(3, 1), 'detected', false);
        for c = size(buf, 2):-1:1
            if buf(1, c) <= t(k) - S.ball_latency + 1e-9 && buf(1, c) > 0
                det.t = buf(1, c); det.valid = true; det.p_cam = buf(2:4, c); det.detected = buf(5, c) > 0.5;
                break
            end
        end
        for i = 1:numel(fe)
            v = g.state.(fe{i});
            if size(v, 1) == numel(tg) && isnumeric(est.(fe{i})), est.(fe{i}) = reshape(v(ig(k), :), [], 1); end
        end
        [s, ball, d] = ballEkf(s, t(k), det, est, P);
        R.valid(k, j) = ball.valid && live(k);
        R.err(k, :, j) = [pT(k, :)' - ball.p; vT(k, :)' - ball.v];
        R.P(k, :, :, j) = d.P;
        R.nis(k, j) = d.nis;
        R.event(k, j) = d.event;
        if isfield(d, 'mode'), R.mode(k, j) = d.mode; end
        if isfield(d, 'hit'), R.hit(k, j) = d.hit; end
    end
end
end
