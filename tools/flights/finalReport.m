function [M, B] = finalReport(folder, out)
%FINALREPORT Tables of the final runs, from the small result file finalWork writes after each flight.
%   [M, B] = finalReport() reads results/final/<nnn>_<W|L|T>_<seed>.mat and writes to docs/analysis
%     final-missions.csv   M, one row per full mission: outcome, times, water, cup angle and the stair metrics
%     final-returns.csv    B, one row per table tennis run (ten balls, standing)
%   and prints a summary per controller. A flight that stopped with an error counts as failed.
arguments
    folder (1,:) char = fullfile(projectRoot(), 'results', 'final')
    out (1,:) char = fullfile(projectRoot(), 'docs', 'analysis')
end
d = dir(fullfile(folder, '*_*_*.mat'));
d = d(~cellfun(@isempty, regexp({d.name}, '^\d{3}_[WLT]_\d\d\.mat$')));
M = table(); B = table();
for k = 1:numel(d)
    a = load(fullfile(d(k).folder, d(k).name));
    if ~isfield(a, 'kind'), continue, end                  % flight still running
    if a.kind == 'T', B = [B; returnsRow(a)]; else, M = [M; missionRow(a)]; end %#ok<AGROW>
end
if ~isempty(M), M = sortrows(M, {'controller', 'seed'}, {'descend', 'ascend'}); writetable(M, fullfile(out, 'final-missions.csv')); end
if ~isempty(B), B = sortrows(B, 'seed'); writetable(B, fullfile(out, 'final-returns.csv')); end
for c = ["W" "L"]
    if isempty(M), break, end
    m = M(M.controller == c, :); n = height(m); if n == 0, continue, end
    fprintf('\nController %s, %d missions (seeds %s)\n', c, n, strjoin(string(m.seed'), ' '));
    fprintf('  success %d | cup up and down without fall or spill %d | falls %d, spills %d, errors %d\n', ...
        nnz(m.success), nnz(m.cup_ok), nnz(m.fall), nnz(m.spill), nnz(m.error));
    fprintf('  balls %d of %d | done after %.0f to %.0f s\n', sum(m.returned), sum(m.balls), min(m.t_done), max(m.t_done));
    fprintf('  spill margin: lowest %.2f, median %.2f, at least 0.5 in %d\n', min(m.margin), median(m.margin, 'omitnan'), nnz(m.margin >= 0.5));
    for w = ["climb" "descend"]
        g = @(v) m.(w + "_" + v);
        fprintf('  %-7s Must %d of %d | %.1f s per riser (median) | margin %.2f | cup %.1f / %.1f deg | edge %.1f cm, riser %.1f cm | torque %.2f speed %.2f | roll %.1f pitch %.1f deg | limit hits %d\n', ...
            w, nnz(g("must")), n, median(g("s_per_riser"), 'omitnan'), min(g("margin")), max(g("cup_rms_deg")), max(g("cup_max_deg")), 100 * min(g("edge_m")), 100 * min(g("next_riser_m")), ...
            max(g("torque")), max(g("speed")), max(g("roll_deg")), max(g("pitch_deg")), sum(g("limit_hits"), 'omitnan'));
    end
    fprintf('  deepest shin in the stairs %.1f cm, deeper than 0.5 cm in %d\n', 100 * max(m.shin_m), nnz(m.shin_m > 0.005));
    fprintf('  largest torque jump at a change of task %.0f %% of the motor limit (Must: 20), above 20 %% in %d\n', 100 * max(m.torque_jump), nnz(m.torque_jump > 0.2));
    bad = m(~m.success, :);
    for i = 1:height(bad)
        fprintf('  not passed: seed %d, last mode %s, fall %d, spill %d, placed %d, balls %d of %d\n', bad.seed(i), bad.last_mode(i), bad.fall(i), bad.spill(i), bad.placed(i), bad.returned(i), bad.balls(i));
    end
end
if ~isempty(B)
    fprintf('\nTable tennis, standing: %d of %d balls in %d runs | fewest %d of 10 | ball position 100 ms ahead at most %.1f mm | foot slip at most %.1f mm\n', ...
        sum(B.returned), sum(B.balls), height(B), min(B.returned), max(B.ball_error_mm), max(B.slip_mm));
end
end

function T = missionRow(a)
R = a.R; ok = isfield(R, 'success');
get = @(f, v) pick(R, f, v);
T = table(string(a.kind), a.seed, ~isempty(a.err), logical(get('success', false)), 'VariableNames', {'controller', 'seed', 'error', 'success'});
T.cup_ok = ok && R.picked && R.top && R.arrived && ~R.fall && ~R.spill;
T.fall = logical(get('fall', false)); T.spill = logical(get('spill', false));
T.picked = logical(get('picked', false)); T.placed = logical(get('placed', false));
T.returned = get('returned', 0); T.balls = get('nBalls', 0);
T.lost_balls = lost(R);
T.margin = get('margin', NaN); T.shin_m = get('shinDepth', NaN); T.last_mode = string(get('lastMode', 'unknown'));
T.t_done = NaN; T.t_scan = NaN; T.torque_jump = NaN;
if isfield(a.rep, 'switches'), T.t_done = a.rep.switches.tDone; T.t_scan = a.rep.scan.tScan; T.torque_jump = max(a.rep.switches.jump); end
for w = ["CLIMB" "DESCEND"]
    p = lower(w) + "_"; v = nan(1, 12); must = false;
    if isfield(a.rep, w)
        r = a.rep.(w); s = r.stairs; must = s.pass.must;
        v = [r.margin rad2deg(r.waiter.rms) rad2deg(r.waiter.max) s.minNosing s.minRiser s.torqueRatio s.speedRatio rad2deg(s.maxRoll) rad2deg(s.maxPitchErr) s.limitHits s.timePerRiser s.touchdowns];
    end
    T.(p + "must") = logical(must);
    names = ["margin" "cup_rms_deg" "cup_max_deg" "edge_m" "next_riser_m" "torque" "speed" "roll_deg" "pitch_deg" "limit_hits" "s_per_riser" "footholds"];
    for i = 1:numel(names), T.(p + names(i)) = double(v(i)); end
end
T.minutes = a.minutes;
end

function T = returnsRow(a)
R = a.R; n = pick(R, 'n', 0); err = NaN; slip = NaN; land = NaN; k = 0;
if n > 0, err = 1e3 * max(R.err100); slip = 1e3 * R.slip; k = nnz(R.returned); land = 100 * median(R.land(:, 1), 'omitnan'); end
T = table(a.seed, ~isempty(a.err), n, k, lost(R), err, slip, land, a.minutes, ...
    'VariableNames', {'seed', 'error', 'balls', 'returned', 'lost_balls', 'ball_error_mm', 'slip_mm', 'landing_depth_cm', 'minutes'});
end

function t = lost(R)
% How the balls ended that were not returned (metrics.ballReturns).
w = string(pick(R, 'why', strings(0, 1))); w = w(:)';
t = strjoin(w(w ~= "returned" & w ~= ""), ' ');
if isempty(t), t = ""; end
end

function v = pick(s, f, v)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); end
end
