function r = ballReturns(run, opts)
%BALLRETURNS FUN-02 to FUN-06: balls returned from the launcher, ground truth only.
%   r = metrics.ballReturns(run). A ball counts as returned when the robot
%   hits it after its bounce on the near half and it next lands on the far
%   half (no net, no floor in between). From run.gt (p_ball, ball_event):
%   r.n         balls launched whose outcome is known by the end of the run
%   r.returned  (n x 1) logical, r.rate share returned
%   r.why       (n x 1) string: returned, missed, net, short, long, wide, volley
%   r.land      (n x 2) landing point behind the hit [x from the near edge, y from the centre line] (NaN: none)
%   r.zone      (n x 1) half it landed in: 1 left, 2 right seen by the robot (0: none)
%   r.err100    (n x 1) FUN-05: distance between the ball's true position at
%               the planned strike time and the position planned 100 ms before
%               it (run.ee_ref: blade centre plus one ball radius), m
%   r.slip      largest horizontal foot slip from the first launch on, m
%   r.pass / r.should: fun02 (70 / 85 %), fun05 (5 / 2 cm, every ball a strike was planned for), fun06.
arguments
    run (1,1) struct
    opts.CheckFall (1,1) logical = true
    opts.Table (1,1) struct = defaultParams().table
end
g = run.gt; G = opts.Table; p0 = defaultParams();
if ~isfield(G, 'frame'), G.frame = [0 0 0]; end
[Rf, f0] = playFrame(G); pF = (g.p_ball - f0') * Rf;     % ball in the table's play frame
ev = int32(g.ball_event(:)); t = g.t(:);
kc = [1; find(diff(ev) ~= 0) + 1];                   % samples where the event changes
kl = kc(ev(kc) == int32(1));                         % LAUNCH
n = numel(kl);
r.returned = false(n, 1); r.why = strings(n, 1); r.land = nan(n, 2); r.zone = zeros(n, 1);
r.err100 = nan(n, 1); r.t_launch = t(kl); r.t_hit = nan(n, 1);
known = false(n, 1);
for i = 1:n
    kEnd = numel(t); if i < n, kEnd = kl(i + 1) - 1; end
    k = kc(kc > kl(i) & kc <= kEnd);
    e = ev(k);
    j = find(e == 3, 1);                             % PADDLE
    if isempty(j)
        known(i) = any(e == 5) || i < n;
        r.why(i) = "missed";
        continue
    end
    r.t_hit(i) = t(k(j));
    if j == 1, r.why(i) = "volley"; known(i) = true; continue, end
    if j == numel(e)
        known(i) = i < n; r.why(i) = "missed"; continue
    end
    known(i) = true;
    q = pF(k(j + 1), 1:2) - [G.x0, G.y0];
    switch e(j + 1)
        case 2
            r.land(i, :) = q;
            if q(1) > G.len / 2
                r.returned(i) = true; r.why(i) = "returned";
                r.zone(i) = 1 + (q(2) < 0);
            else
                r.why(i) = "short";
            end
        case 4
            r.why(i) = "net";
        otherwise                                    % floor
            r.land(i, :) = q;
            kx = find(pF(k(j):k(j + 1), 1) - G.x0 > G.len, 1);
            if ~isempty(kx), r.why(i) = "long"; elseif abs(q(2)) > G.width / 2, r.why(i) = "wide"; else, r.why(i) = "short"; end
    end
end
if isfield(run, 'ee_ref')
    E = run.ee_ref;
    for i = 1:n
        th = r.t_hit(i);
        if isnan(th)                                 % missed: the strike time last planned for this ball
            tEnd = inf; if i < n, tEnd = t(kl(i + 1)); end
            kp = find(E.t > t(kl(i)) & E.t < tEnd & E.t_hit > E.t, 1, 'last');
            if isempty(kp), continue, end
            th = E.t_hit(kp);
        end
        ke = find(E.t <= th - 0.1, 1, 'last');
        if isempty(ke) || E.t_hit(ke) <= E.t(ke), continue, end
        w = E.q(ke, 1); x = E.q(ke, 2); y = E.q(ke, 3); z = E.q(ke, 4);
        R = [1 - 2 * (y^2 + z^2), 2 * (x * y - w * z), 2 * (x * z + w * y); 2 * (x * y + w * z), 1 - 2 * (x^2 + z^2), 2 * (y * z - w * x); 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x^2 + y^2)];
        c = E.p(ke, :)' + R * p0.paddle.offset(:) + p0.ball.r * R(:, 3);
        tb = min([E.t_hit(ke), r.t_hit(i) - 0.004]); th = E.t_hit(ke); kb = find(t <= tb, 1, 'last');     % last true sample before the hit
        pb = g.p_ball(kb, :)' + g.v_ball(kb, :)' * (th - t(kb));
        r.err100(i) = norm(c - pb);
    end
end
f = {'returned', 'why', 'land', 'zone', 'err100', 't_launch', 't_hit'};
for i = 1:numel(f), r.(f{i}) = r.(f{i})(known, :); end
r.n = nnz(known);
r.rate = mean(r.returned);
r.slip = 0;
if n > 0 && isfield(g, 'state') && isfield(g.state, 'p_feet')
    pf = g.state.p_feet(kl(1):end, 1:2, :);
    d = pf - pf(1, :, :);
    r.slip = max(sqrt(sum(d .^ 2, 2)), [], 'all');
end
fall = false;
if opts.CheckFall, o = metrics.runOutcome(run); fall = o.fall; end
em = max(r.err100);
r.pass = struct('fun02', r.rate >= 0.70, 'fun05', em <= 0.05, 'fun06', r.slip < 0.02 && ~fall);
r.should = struct('fun02', r.rate >= 0.85, 'fun05', em <= 0.02);
end
