function r = ballOutcome(run, opts)
%BALLOUTCOME FUN-01 keep-up bounces and FUN-06 balance, ground truth only.
%   r = metrics.ballOutcome(run). From run.gt:
%   r.hits    consecutive paddle hits: upward jumps of the true ball's
%             vertical velocity (gt.v_ball, more than opts.DvMin in one
%             sample, while the ball is in play) before the ball is lost
%             (gt.ball_event OUT) or the run ends.
%   r.lost    the ball reached the floor; r.tLost its time (NaN if not).
%   r.tFirst / r.tLast  first and last hit times (NaN without hits).
%   r.apex    median height of the ball's apexes above the hit points (m).
%   r.slip    largest horizontal foot slip during the keep-up (FUN-06, m).
%   r.pass.fun01 = hits >= 20 (Must), r.should.fun01 = hits >= 50;
%   r.pass.fun06 = slip < 2 cm and no fall (metrics.runOutcome rule).
arguments
    run (1,1) struct
    opts.DvMin (1,1) double = 0.5      % m/s, smallest velocity jump counted as a hit
    opts.CheckFall (1,1) logical = true   % false: skip metrics.runOutcome (unit tests)
end
g = run.gt;
t = g.t(:);
vz = g.v_ball(:, 3);
pz = g.p_ball(:, 3);
ev = g.ball_event(:);
inPlay = ev == BallEvent.LAUNCH | ev == BallEvent.PADDLE;
jump = [false; diff(vz) > opts.DvMin] & inPlay;
kOut = find(ev == BallEvent.OUT, 1);
r.lost = ~isempty(kOut);
r.tLost = NaN;
if r.lost
    r.tLost = t(kOut);
    jump(kOut:end) = false;
end
kh = find(jump);
r.hits = numel(kh);
r.tFirst = NaN; r.tLast = NaN; r.apex = NaN;
if ~isempty(kh)
    r.tFirst = t(kh(1)); r.tLast = t(kh(end));
    ap = zeros(numel(kh) - 1, 1);
    for i = 1:numel(kh) - 1
        ap(i) = max(pz(kh(i):kh(i + 1))) - pz(kh(i));
    end
    if ~isempty(ap), r.apex = median(ap); end
end
% FUN-06: foot slip and falls from the first hit to the end of play
k0 = 1; if ~isempty(kh), k0 = kh(1); end
k1 = numel(t); if r.lost, k1 = kOut; end
pf = g.state.p_feet(k0:k1, 1:2, :);
r.slip = 0;
if ~isempty(pf)
    d = pf - pf(1, :, :);
    r.slip = max(sqrt(sum(d .^ 2, 2)), [], 'all');
end
fall = false;
if opts.CheckFall
    o = metrics.runOutcome(run);
    fall = o.fall;
end
r.pass.fun01 = r.hits >= 20;
r.should.fun01 = r.hits >= 50;
r.pass.fun06 = r.slip < 0.02 && ~fall;
end
