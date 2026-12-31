function [T, D] = compareLegs(direction, filesW, filesL, opts)
%COMPARELEGS Leg work of controller W and of the learned legs L on the same stairs, with the limits.
%   T = compareLegs('up', filesW, filesL)    climb, cell arrays of saved runs (openRun);
%   T = compareLegs('down', filesW, filesL)  way down backward. The first file of each list is drawn in the gait figure,
%   all of them (same seeds in both lists) go into the statistics.
%   Figures (PNG, results/compare/<direction>_*.png):
%     gait     path of the feet and the body over the stairs, and which foot is on the ground when
%     force    vertical force and friction use over one ground contact, landing, weight per foot
%     torque   torque of hip, thigh and calf over one ground contact, front and rear legs
%     split    share of each joint in the torque of a standing leg, and how close each one gets to its limit
%     motor    every torque-speed sample against the motor's limit
%   T: one row per run. Everything is ground truth, for the stretch in which the body crosses the stairs
%   (opts.X, base position in m), the same for both controllers.
%   Limits: motor torque and speed (plantParams), the friction of the ground in the run, and the limits controller W
%   sets itself (controlWParams: 900 N in the plan, 1200 N per foot, friction 0.4, 90 % of the torque).
%   The learned legs know no force or friction limit; training only made torque and slipping cost reward.
arguments
    direction (1,:) char {mustBeMember(direction, {'up', 'down'})}
    filesW cell
    filesL cell
    opts.X (1,2) double = [0.65 2.75]
    opts.Out (1,:) char = fullfile(projectRoot(), 'results', 'compare')
end
if ~isfolder(opts.Out), mkdir(opts.Out); end
ct = ["W" "L"]; D = cell(1, 2); fl = {filesW, filesL}; T = table();
for c = 1:2
    for k = 1:numel(fl{c})
        s = legData(fl{c}{k}, direction, opts);
        D{c} = [D{c}, s]; T = [T; [table(ct(c), s.seed, 'VariableNames', {'ctrl', 'seed'}), struct2table(s.stat)]]; %#ok<AGROW>
    end
end
L = limits();
L.mu = min(cellfun(@(d) min([d.mu]), D));
name = {'Controller W', 'Learned legs (L)'};
col = [0.145 0.490 0.878; 0.957 0.447 0.188];       % W blue, L orange, in every figure
way = struct('up', 'climbing', 'down', 'walking down backward').(direction);
drawGait(D, name, col, way, fullfile(opts.Out, [direction '_gait.png']));
drawForce(D, name, col, way, L, fullfile(opts.Out, [direction '_force.png']));
drawTorque(D, name, col, way, L, fullfile(opts.Out, [direction '_torque.png']));
drawSplit(D, name, col, way, L, fullfile(opts.Out, [direction '_split.png']));
drawMotor(D, name, col, way, L, fullfile(opts.Out, [direction '_motor.png']));
writetable(T, fullfile(opts.Out, [direction '.csv']));
end

% --- data --------------------------------------------------------------------
function s = legData(file, direction, opts)
% Only the needed signals of the stretch on the stairs; kept in a small file, the runs have up to 200 MB.
folder = fullfile(projectRoot(), 'results', 'runs');
if ~isfile(file), d = dir(fullfile(folder, ['*' file '*.mat'])); assert(isscalar(d), '%d runs match %s', numel(d), file); file = fullfile(d.folder, d.name); end
[~, base] = fileparts(file); small = fullfile(opts.Out, 'data', [base '_' direction '.mat']);
if isfile(small), a = load(small); a = a.a; else
    [run, info] = openRun(file); g = run.gt; x = g.state.p_WB(:, 1); t = g.t(:);
    if strcmp(direction, 'up'), i0 = find(x > opts.X(1), 1); i1 = i0 + find(x(i0:end) > opts.X(2), 1) - 1;
    else, i0 = find(x > opts.X(2), 1, 'last'); i1 = i0 + find(x(i0:end) < opts.X(1), 1) - 1; end
    assert(~isempty(i0) && ~isempty(i1), '%s does not cross the stairs', base);
    pad = max(i0 - 500, 1):min(i1 + 500, numel(t));           % 1 s more on both sides, for whole contacts
    sc = run.scenario; dh = double(sc.riser_dh(1, :))'; dt = double(sc.tread_dd(1, :))';
    a = struct('seed', info.cfg.seed, 'mu', double(sc.mu(1)), 't', t(pad), 'in', pad(:) >= i0 & pad(:) <= i1, 'p', g.state.p_WB(pad, :), ...
        'feet', g.state.p_feet(pad, :, :), 'f', g.f_contact(pad, :, :), 'tau', g.tau_applied(pad, 1:12), 'q', g.state.q(pad, 1:12), ...
        'qd', g.state.qd(pad, 1:12), 'env', envGeometry('S17', 6, dh, dt), 'mass', double(run.plant_mass.value(1)), 'file', base);
    if ~isfolder(fileparts(small)), mkdir(fileparts(small)); end
    save(small, 'a');
end
s = a; s.fz = squeeze(a.f(:, 3, :)); s.ft = squeeze(vecnorm(a.f(:, 1:2, :), 2, 2)); dt = median(diff(a.t));
s.on = false(size(s.fz)); s.con = zeros(0, 4);                % contacts: leg, first, last sample, inside the stretch
for i = 1:4
    on = s.fz(:, i) > 3;                                    % W holds a fresh foot at about 20 N before it loads it
    on = ~dropShort(~dropShort(on, 0.06 / dt), 0.03 / dt);    % no touch shorter than 60 ms, no gap shorter than 30 ms
    s.on(:, i) = on; e = diff([0; on; 0]); b = find(e == 1); z = find(e == -1) - 1;
    k = b > 1 & z < numel(on) & a.in(b);
    s.con = [s.con; i * ones(nnz(k), 1), b(k), z(k), z(k) - b(k)];
end
u = linspace(0, 1, 101); n = size(s.con, 1); s.Fz = zeros(n, 101); s.Mu = zeros(n, 101); s.Tau = zeros(n, 101, 3); s.Land = nan(n, 41);
for k = 1:n
    i = s.con(k, 1); j = s.con(k, 2):s.con(k, 3); w = linspace(0, 1, numel(j));
    s.Fz(k, :) = interp1(w, s.fz(j, i), u); r = s.ft(j, i) ./ max(s.fz(j, i), 1); r(s.fz(j, i) < 50) = NaN; s.Mu(k, :) = interp1(w, r, u);
    for m = 1:3, h = a.tau(j, 3 * (i - 1) + m); if m == 1 && mod(i, 2) == 0, h = -h; end, s.Tau(k, :, m) = interp1(w, h, u); end   % left hips mirrored
    j = max(s.con(k, 2) - 5, 1) + (0:40); j = j(j <= numel(a.t)); s.Land(k, 1:numel(j)) = s.fz(j, i);          % 10 ms before to 70 ms after touchdown
end
I = a.in; T = nnz(I) * dt; L = limits(); nOn = sum(s.on(I, :), 2); tau = a.tau(I, :); qd = a.qd(I, :); R = abs(tau) ./ repmat(L.tau, 1, 4);
J = @(M, m) M(:, m:3:12); all_ = mean(abs(tau), 'all') * 3; heat = mean(tau .^ 2, 'all') * 3;
lift = zeros(0, 1); stride = lift; swing = lift;
for i = 1:4
    c = s.con(s.con(:, 1) == i, :);
    for k = 1:size(c, 1) - 1
        z = a.feet(c(k, 3):c(k + 1, 2), 3, i); lift(end + 1, 1) = max(z) - max(z([1 end])); swing(end + 1, 1) = numel(z) * dt; %#ok<AGROW>
        stride(end + 1, 1) = abs(a.feet(c(k + 1, 2), 1, i) - a.feet(c(k, 3), 1, i)); %#ok<AGROW>
    end
end
td = arrayfun(@(k) a.feet(min(s.con(k, 2) + 10, end), 1, s.con(k, 1)), (1:n)'); xr = a.env.x0(2:7)'; nos = inf(n, 1); ris = nos;
for k = 1:n, b = xr(xr <= td(k)); h = xr(xr > td(k)); if ~isempty(b), nos(k) = td(k) - b(end); end, if ~isempty(h), ris(k) = h(1) - td(k); end, end
use = s.ft(I, :) ./ max(s.fz(I, :), 1); use = use(s.fz(I, :) > 50);
s.load = 100 * mean(s.fz(I, :)) / sum(mean(s.fz(I, :)));     % share of the weight per foot
ab = abs(tau); on4 = s.on(I, :);
for h = 1:2, v = zeros(1, 3); for m = 1:3, for i = 2 * h - 1:2 * h, v(m) = v(m) + sum(ab(on4(:, i), 3 * (i - 1) + m)); end, end, s.split(h, :) = 100 * v / sum(v); end     % front, rear legs on the ground
s.stat = struct('time_s', T, 'speed', diff(opts.X) / T, 'steps', n, 'steps_per_leg_s', n / 4 / T, 'duty', mean(nOn) / 4, 'feet_mean', mean(nOn), ...
    'below3_pct', 100 * mean(nOn < 3), 'below2_pct', 100 * mean(nOn < 2), 'none_pct', 100 * mean(nOn == 0), 'contact_s', median(s.con(:, 4)) * dt, 'swing_s', median(swing), ...
    'step_length', median(stride), 'lift_cm', 100 * median(lift), 'nosing_min_cm', 100 * min(nos), 'riser_min_cm', 100 * min(ris), ...
    'fz_med_peak', median(max(s.Fz, [], 2)), 'fz_p99', pct(s.fz(I, :), 99), 'fz_max', max(s.fz(I, :), [], 'all'), 'mu_ground', a.mu, 'mu_p95', pct(use, 95), 'over04_pct', 100 * mean(use > 0.4), ...
    'at_cone_pct', 100 * mean(use > 0.95 * a.mu), 'joint_margin_deg', rad2deg(min(min(a.q(I, :) - L.lo, L.hi - a.q(I, :)), [], 'all')), 'share_hip', 100 * mean(abs(J(tau, 1)), 'all') / all_, 'share_thigh', 100 * mean(abs(J(tau, 2)), 'all') / all_, ...
    'share_calf', 100 * mean(abs(J(tau, 3)), 'all') / all_, 'heat_hip', 100 * mean(J(tau, 1) .^ 2, 'all') / heat, 'heat_thigh', 100 * mean(J(tau, 2) .^ 2, 'all') / heat, 'heat_calf', 100 * mean(J(tau, 3) .^ 2, 'all') / heat, ...
    'rms_hip', rms(J(tau, 1), 'all'), 'rms_thigh', rms(J(tau, 2), 'all'), 'rms_calf', rms(J(tau, 3), 'all'), 'peak_hip', 100 * max(J(R, 1), [], 'all'), 'peak_thigh', 100 * max(J(R, 2), [], 'all'), 'peak_calf', 100 * max(J(R, 3), [], 'all'), ...
    'p99_hip', 100 * pct(J(R, 1), 99), 'p99_thigh', 100 * pct(J(R, 2), 99), 'p99_calf', 100 * pct(J(R, 3), 99), 'speed_peak_pct', 100 * max(abs(qd) ./ repmat(L.w, 1, 4), [], 'all'), ...
    'work_J', sum(max(tau .* qd, 0), 'all') * dt, 'tau2_int', sum(tau .^ 2, 'all') * dt);
end

function on = dropShort(on, n)
e = diff([0; on; 0]); b = find(e == 1); z = find(e == -1) - 1;
for k = find(z - b + 1 < n)', if b(k) > 1 && z(k) < numel(on), on(b(k):z(k)) = false; end, end
end

function y = pct(x, p)
x = sort(x(~isnan(x))); if isempty(x), y = NaN; else, y = x(max(1, round(p / 100 * numel(x)))); end
end

function y = pctCols(X, p)
y = arrayfun(@(j) pct(X(:, j), p), 1:size(X, 2));
end

function L = limits()
persistent K, if ~isempty(K), L = K; return, end
P = plantParams(); C = controlWParams();
L.tau = P.motor.tau_max(1:3)'; L.w = P.motor.w_max(1:3)'; L.knee = P.motor.knee; L.zero = P.motor.w_zero;
rb = b2z1Tree('floating'); nm = b2z1JointMap(); L.lo = zeros(1, 12); L.hi = L.lo;
for k = 1:12, for b = 1:rb.NumBodies, J = rb.Bodies{b}.Joint; if strcmp(J.Name, nm{k}), L.lo(k) = J.PositionLimits(1); L.hi(k) = J.PositionLimits(2); end, end, end
L.margin = C.qp.tau_margin; L.muW = C.qp.mu; L.fPlan = C.mpc.fz_max; L.fFoot = C.qp.fz_max; K = L;
end

% --- figures -----------------------------------------------------------------
function [f, tl] = sheet(m, n, w, h, ttl, sub)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [20 20 w h]); theme(f, 'light');
tl = tiledlayout(f, m, n, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, ttl, 'FontSize', 15, 'FontWeight', 'bold', 'Color', ink(1)); subtitle(tl, sub, 'FontSize', 11, 'Color', ink(2));
end
function c = ink(k), c = [0.098 0.098 0.098; 0.4 0.4 0.4; 0.906 0.906 0.906]; c = c(k, :); end
function ax = tile(varargin)
ax = nexttile(varargin{:}); hold(ax, 'on'); box(ax, 'off'); grid(ax, 'on'); ax.GridColor = ink(3); ax.GridAlpha = 1; ax.FontSize = 10; ax.XColor = ink(2); ax.YColor = ink(2); ax.Toolbar.Visible = 'off'; ax.Layer = 'bottom';
end
function out(f, file), exportgraphics(f, file, 'Resolution', 170); close(f); fprintf('compareLegs: %s\n', file); end
function lim(ax, y, txt, c, where)
yline(ax, y, '--', txt, 'Color', c, 'LineWidth', 1.3, 'FontSize', 9, 'LabelHorizontalAlignment', where, 'HandleVisibility', 'off');
end
function band(ax, X, c, name, x1)
x = linspace(0, 100, size(X, 2)); if nargin > 4, x = x / 100 * x1; end, lo = pctCols(X, 10); hi = pctCols(X, 90); ok = ~isnan(lo); x = x(ok); lo = lo(ok); hi = hi(ok); X = X(:, ok);
patch(ax, [x fliplr(x)], [lo fliplr(hi)], c, 'FaceAlpha', 0.16, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, x, pctCols(X, 50), 'Color', c, 'LineWidth', 2, 'DisplayName', name);
end
function d = pool(S, f, legs)
d = [];
for s = S, k = ismember(s.con(:, 1), legs); d = [d; s.(f)(k, :, :)]; end %#ok<AGROW>
end
function t = seeds(D), t = strjoin(arrayfun(@num2str, [D{1}.seed], 'uni', 0), ', '); end

function drawGait(D, name, col, way, file)
[f, tl] = sheet(4, 2, 1300, 820, ['Gait shape, ' way], sprintf('Seed %d. Above: paths of the right feet and of the body over the stairs. Below: the same 6 s for both, a bar while the foot is on the ground.', D{1}(1).seed));
leg = {'front right', 'front left', 'rear right', 'rear left'}; mk = [0.35 0.75];
for c = 1:2
    s = D{c}(1); ax = tile(tl, c, [2 1]); E = s.env;
    for k = 2:7, patch(ax, [E.x0(k) E.x1(k) E.x1(k) E.x0(k)], [0 0 E.top(k) E.top(k)], [0.90 0.90 0.90], 'EdgeColor', [0.76 0.76 0.76], 'HandleVisibility', 'off'); end
    plot(ax, s.p(:, 1), s.p(:, 3), 'Color', ink(1), 'LineWidth', 2, 'DisplayName', 'body');
    h = [1 3]; ls = {'-', ':'};
    for i = 1:2
        z = squeeze(s.feet(:, 3, h(i))) - 0.032; x = squeeze(s.feet(:, 1, h(i)));
        plot(ax, x, z, ls{i}, 'Color', col(c, :), 'LineWidth', 1.8, 'DisplayName', [leg{h(i)} ' foot']);
        k = s.con(s.con(:, 1) == h(i), 2);
        plot(ax, x(k), z(k), 'o', 'MarkerSize', 7, 'MarkerFaceColor', col(c, :), 'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');
    end
    xlim(ax, [0.2 3.3]); ylim(ax, [-0.05 1.75]); xlabel(ax, 'along the stairs (m)'); ylabel(ax, 'height (m)');
    title(ax, sprintf('%s: %.1f s for the stairs, %d steps', name{c}, s.stat.time_s, s.stat.steps), 'FontSize', 12, 'Color', ink(1)); legend(ax, 'Location', 'northwest', 'Box', 'off');
    ax = tile(tl, 4 + c, [2 1]); m = mean(s.t(s.in)); m = max(m, s.t(1) + 3); w = m + [-3 3];
    for i = 1:4
        on = s.on(:, i); e = diff([0; on; 0]); b = find(e == 1); z = find(e == -1) - 1;
        for k = 1:numel(b)
            q = [max(s.t(b(k)), w(1)) min(s.t(z(k)), w(2))] - w(1);
            if q(2) > q(1), patch(ax, q([1 2 2 1]), 5 - i + 0.3 * [-1 -1 1 1], col(c, :), 'EdgeColor', 'none'); end
        end
    end
    xlim(ax, [0 6]); ylim(ax, [0.4 4.6]); set(ax, 'YTick', 1:4, 'YTickLabel', fliplr(leg)); xlabel(ax, 'time (s)');
    title(ax, sprintf('%.1f feet on the ground on average, fewer than 3 for %.0f %% of the time', s.stat.feet_mean, s.stat.below3_pct), 'FontSize', 10, 'FontWeight', 'normal', 'Color', ink(1));
end
out(f, file);
end

function drawForce(D, name, col, way, L, file)
[f, tl] = sheet(2, 3, 1600, 820, ['Force of one foot while it is on the ground, ' way], sprintf('Line: median of all contacts, band: 10th to 90th percentile. Seeds %s. Dashed: limits.', seeds(D)));
part = {'Front feet', 'Rear feet'}; lg = {[1 2], [3 4]}; ax = gobjects(2, 2);
for j = 1:2
    ax(1, j) = tile(tl, j); for c = 1:2, band(ax(1, j), pool(D{c}, 'Fz', lg{j}), col(c, :), name{c}); end
    lim(ax(1, j), L.fPlan, 'W, planned force at most 900 N', col(1, :), 'left'); lim(ax(1, j), L.fFoot, 'W, at most 1200 N per foot', col(1, :), 'left');
    yline(ax(1, j), D{1}(1).mass * 9.81, ':', 'weight of the whole robot', 'Color', ink(2), 'FontSize', 9, 'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
    ylim(ax(1, j), [0 1300]); title(ax(1, j), part{j}, 'FontSize', 12, 'Color', ink(1)); ylabel(ax(1, j), 'vertical force (N)');
    ax(2, j) = tile(tl, 3 + j); for c = 1:2, band(ax(2, j), pool(D{c}, 'Mu', lg{j}), col(c, :), name{c}); end
    lim(ax(2, j), L.muW, 'W, friction it counts on: 0.4', col(1, :), 'left'); lim(ax(2, j), L.mu, sprintf('slides: %.2f, slipperiest of these stairs', L.mu), ink(1), 'left');
    ylim(ax(2, j), [0 0.8]); ylabel(ax(2, j), 'sideways / vertical force'); xlabel(ax(2, j), 'share of the contact (%)');
end
legend(ax(1, 1), 'Location', 'southeast', 'Box', 'off');
a = tile(tl, 3); for c = 1:2, band(a, cat(1, D{c}.Land), col(c, :), name{c}, 80); end
lim(a, L.fFoot, 'W, at most 1200 N per foot', col(1, :), 'right'); title(a, 'Landing, all feet', 'FontSize', 12, 'Color', ink(1)); xlabel(a, 'time (ms), touchdown at 10'); ylabel(a, 'vertical force (N)'); ylim(a, [0 max(1300, a.YLim(2))]);
a = tile(tl, 6); M = [mean(cat(1, D{1}.load), 1); mean(cat(1, D{2}.load), 1)]'; bars(a, M, col, {'front right', 'front left', 'rear right', 'rear left'}, name, 'share of the weight (%)', 'Weight carried by each foot, whole stairs', '%.0f'); ylim(a, [0 60]); yline(a, 25, ':', 'LineWidth', 1, 'Color', ink(2), 'HandleVisibility', 'off');
out(f, file);
end

function drawTorque(D, name, col, way, L, file)
[f, tl] = sheet(2, 3, 1400, 800, ['Joint torque of one leg while its foot is on the ground, ' way], sprintf('Line: median of all contacts, band: 10th to 90th percentile. Seeds %s. Dashed: motor limit (black), 90 %% of it (W''s own limit, blue).', seeds(D)));
part = {'Front legs', 'Rear legs'}; lg = {[1 2], [3 4]}; jn = {'hip', 'thigh', 'calf'};
for r = 1:2, for m = 1:3
    ax = tile(tl, 3 * (r - 1) + m); 
    for c = 1:2, X = pool(D{c}, 'Tau', lg{r}); band(ax, X(:, :, m), col(c, :), name{c}); end
    for sg = [-1 1], yline(ax, sg * L.tau(m), '--', 'Color', ink(1), 'LineWidth', 1.3, 'HandleVisibility', 'off'); yline(ax, sg * L.margin * L.tau(m), '--', 'Color', col(1, :), 'LineWidth', 1.1, 'HandleVisibility', 'off'); end
    ylim(ax, 1.08 * L.tau(m) * [-1 1]); title(ax, sprintf('%s, %s', part{r}, jn{m}), 'FontSize', 12, 'Color', ink(1));
    if m == 1, ylabel(ax, 'torque (N m)'); end, if r == 2, xlabel(ax, 'share of the contact (%)'); end
    if r == 1 && m == 1, legend(ax, 'Location', 'southeast', 'Box', 'off'); end
end, end
out(f, file);
end

function drawSplit(D, name, col, way, L, file)
[f, tl] = sheet(1, 3, 1400, 520, ['How the three joints of a leg share the torque, ' way], sprintf('Sum of the absolute torques, seeds %s. Right: largest torque, standing and swinging.', seeds(D)));
jn = {'hip', 'thigh', 'calf'}; part = {'Front', 'Rear'}; S = cell(1, 2); for c = 1:2, S{c} = [D{c}.stat]; end
for h = 1:2
    M = cell2mat(cellfun(@(d) mean(cell2mat(arrayfun(@(e) e.split(h, :)', d, 'uni', 0)), 2), D, 'uni', 0)); ax = tile(tl, h);
    bars(ax, M, col, jn, name, 'share of the torque of the leg (%)', [part{h} ' legs, foot on the ground'], '%.0f'); ylim(ax, [0 100]); if h == 1, legend(ax, 'Location', 'northwest', 'Box', 'off'); end
end
ax = tile(tl, 3); pk = cell2mat(cellfun(@(s) [max([s.peak_hip]); max([s.peak_thigh]); max([s.peak_calf])], S, 'uni', 0));
bars(ax, pk, col, jn, name, 'largest torque (% of the motor limit)', 'Closest to the limit', '%.0f'); ylim(ax, [0 112]);
lim(ax, 100, 'motor limit', ink(1), 'left'); lim(ax, 100 * L.margin, 'W''s own limit: 90 %', col(1, :), 'left'); out(f, file);
end
function bars(ax, M, col, jn, name, yl, ttl, fmt)
b = bar(ax, M, 0.75); for c = 1:2, b(c).FaceColor = col(c, :); b(c).EdgeColor = 'w'; b(c).LineWidth = 1.5; b(c).DisplayName = name{c}; text(ax, b(c).XEndPoints, b(c).YEndPoints + 2, compose(fmt, M(:, c)), 'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', ink(1)); end
set(ax, 'XTick', 1:numel(jn), 'XTickLabel', jn, 'XGrid', 'off'); ylabel(ax, yl); title(ax, ttl, 'FontSize', 12, 'Color', ink(1));
end

function drawMotor(D, name, col, way, L, file)
[f, tl] = sheet(2, 3, 1400, 820, ['Torque and speed of every leg joint against the motor''s limit, ' way], sprintf('One dot every 4 ms, all legs, seeds %s. Black: what the motor can give. Red dotted: rated speed. Blue dashed: 90 %% of the torque, W''s own limit.', seeds(D)));
jn = {'hip', 'thigh', 'calf'};
for c = 1:2, for m = 1:3
    ax = tile(tl, 3 * (c - 1) + m); w = L.w(m); T = L.tau(m); a = L.knee * w; z = L.zero * w;
    for s = D{c}, k = find(s.in); k = k(1:2:end); plot(ax, reshape(s.qd(k, m:3:12), [], 1), reshape(s.tau(k, m:3:12), [], 1), '.', 'Color', col(c, :), 'MarkerSize', 3); end
    plot(ax, [-1.3 * w a z], [T T 0], 'Color', ink(1), 'LineWidth', 1.6); plot(ax, [1.3 * w -a -z], [-T -T 0], 'Color', ink(1), 'LineWidth', 1.6);
    if c == 1, yline(ax, L.margin * T, '--', 'Color', col(1, :), 'LineWidth', 1.1); yline(ax, -L.margin * T, '--', 'Color', col(1, :), 'LineWidth', 1.1); end
    for sg = [-1 1], xline(ax, sg * w, ':', 'Color', [0.86 0.24 0.24], 'LineWidth', 1.4); end, xlim(ax, 1.25 * w * [-1 1]); ylim(ax, 1.1 * T * [-1 1]); title(ax, sprintf('%s, %s', name{c}, jn{m}), 'FontSize', 12, 'Color', ink(1));
    if m == 1, ylabel(ax, 'torque (N m)'); end, if c == 2, xlabel(ax, 'joint speed (rad/s)'); end
end, end
out(f, file);
end
