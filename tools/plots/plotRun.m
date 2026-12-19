function figs = plotRun(which, opts)
%PLOTRUN Plots of a saved run: all states, all torques, estimate against ground truth.
%   plotRun                     the newest saved run, every plot
%   plotRun('S17')              the newest run whose file name contains the text
%   plotRun(file)               that file (openRun('list') shows what is there)
%   plotRun(.., 'Groups', {'base', 'legTorques'})   only these plots
%   plotRun(.., 'Save', true)   also as PNG in results/plots/<run>/
%   plotRun(.., 'Time', [20 26.4])   only these seconds, axes fitted to them, with
%                               the time each leg swings shaded (PNG: <plot>_20-26.4s)
%   plotRun(.., 'Replay', true) a run on ground truth has no estimate: run the
%                               base filter offline on its sensors with noise
%
%   Groups: base, legAngles, legSpeeds, arm, legTorques, armTorques, feet, hand,
%   cup (if carried), ball (if in play), error (estimate minus truth, with the
%   filter's own 3-sigma band; only with an estimate).
%   Tracking errors, commanded minus ground truth: baseErr, legAnglesErr,
%   legSpeedsErr, armErr, legTorquesErr, armTorquesErr, handErr. Each title has
%   the RMS and the largest error; rare spikes over twice the rest leave the axis.
%   Blue = ground truth, orange = estimated or measured, green = commanded.
%   The time axes of a figure zoom together.
arguments
    which (1,:) char = ''
    opts.Groups cell = {}
    opts.Save (1,1) logical = false
    opts.Visible (1,1) logical = true
    opts.Replay (1,1) logical = false
    opts.Time (1,:) double = []
end
[run, info, ~, file] = openRun(which);
[~, base] = fileparts(file);
D = prepare(run, info, opts.Replay);
D.title = strrep(base, '_', ' ');
suffix = '';
if ~isempty(opts.Time)
    assert(numel(opts.Time) == 2 && opts.Time(2) > opts.Time(1), 'Time is [start end] in s');
    suffix = sprintf('_%g-%gs', opts.Time);
end

all_ = {'base', @plotBase; 'legAngles', @plotLegAngles; 'legSpeeds', @plotLegSpeeds; 'arm', @plotArm; ...
    'legTorques', @plotLegTorques; 'armTorques', @plotArmTorques; 'feet', @plotFeet; 'hand', @plotHand; ...
    'legAnglesErr', @plotLegAnglesErr; 'legSpeedsErr', @plotLegSpeedsErr; 'armErr', @plotArmErr; ...
    'legTorquesErr', @plotLegTorquesErr; 'armTorquesErr', @plotArmTorquesErr};
if isfield(run, 'body_ref'), all_(end+1, :) = {'baseErr', @plotBaseErr}; end
if hasHandRef(run), all_(end+1, :) = {'handErr', @plotHandErr}; end
if any(run.gt.cup.active), all_(end+1, :) = {'cup', @plotCup}; end
if isfield(run, 'ball') && any(run.ball.tracking), all_(end+1, :) = {'ball', @plotBall}; end
if D.hasEst, all_(end+1, :) = {'error', @plotError}; end
if ~isempty(opts.Groups)
    miss = setdiff(opts.Groups, all_(:, 1));
    assert(isempty(miss), 'Not available for this run: %s. Available: %s', strjoin(miss, ', '), strjoin(all_(:, 1)', ', '));
    all_ = all_(ismember(all_(:, 1), opts.Groups), :);
end
figs = gobjects(1, size(all_, 1));
for k = 1:size(all_, 1)
    figs(k) = figure('Name', all_{k, 1}, 'NumberTitle', 'off', 'Visible', opts.Visible, 'Color', 'w', ...
        'Units', 'pixels', 'Position', [60 60 1400 900], 'Tag', 'plotRun');
    try theme(figs(k), 'light'); catch, end
    all_{k, 2}(D);
    ax = findobj(figs(k), 'Type', 'axes');
    linkaxes(ax, 'x');
    if isempty(opts.Time)
        xlim(ax(1), [D.t(1) D.t(end)]);
    else
        zoomTo(ax, opts.Time, D);
    end
    if opts.Save
        out = fullfile(projectRoot(), 'results', 'plots', base);
        if ~isfolder(out), mkdir(out); end
        exportgraphics(figs(k), fullfile(out, [all_{k, 1} suffix '.png']), 'Resolution', 150);
    end
end
if opts.Visible && ~batchStartupOptionUsed
    set(figs, 'WindowStyle', 'docked');       % one window with a tab per plot
end
if opts.Save, fprintf('Plots: %s\n', out); end
end

% --- data ------------------------------------------------------------------
function D = prepare(run, info, replay)
D.run = run;
D.G = run.gt.state;
D.t = run.gt.t;
D.est = run.est;
src = 'GT';
if isfield(info.cfg, 'stateSource'), src = info.cfg.stateSource; end
D.hasEst = ~strcmp(src, 'GT');
D.full = D.hasEst;                 % joints, hand and cup estimates too
D.note = 'controller ran on the filter''s estimate';
if ~D.hasEst
    D.note = 'controller ran on ground truth, so there is no estimate to compare';
    if replay
        R = ekfReplay(run, 1);
        D.est = R.est{1};
        D.hasEst = true;
        D.note = 'controller ran on ground truth; estimate from the filter replayed offline with sensor noise';
    end
end
if D.hasEst
    i = interp1(D.t, 1:numel(D.t), D.est.t, 'nearest', 'extrap');
    f = {'p_WB', 'q_WB', 'v_WB', 'w_B', 'contact'};
    for k = 1:numel(f), D.Ge.(f{k}) = D.G.(f{k})(i, :); end
    D.Ge.t = D.est.t;
end
% torque asked for, before the motor limits
c = run.cmd;
D.tauCmd = c.tau_ff + c.kp .* (c.q_des - D.G.q) + c.kd .* (c.qd_des - D.G.qd);
D.lim = plantParams().motor.tau_max(:)';
D.leg = {'FR', 'FL', 'RR', 'RL'};
D.part = {'hip', 'thigh', 'calf'};
end

% --- plots -----------------------------------------------------------------
function plotBase(D)
tl = layout(D, 4, 3, 'Body state');
ref = isfield(D.run, 'body_ref');
xyz = 'xyz'; rpy = {'roll', 'pitch', 'yaw'};
for j = 1:3
    nexttile(tl, j); truth(D, D.G.p_WB(:, j)); est(D, 'p_WB', j, 1);
    if ref, cmdLine(D.run.body_ref.t, D.run.body_ref.p_now(:, j)); end
    tag(['position ' xyz(j)], 'm');
    nexttile(tl, 3 + j); e = euler(D.G.q_WB); truth(D, e(:, j));
    if D.hasEst, ee = euler(D.est.q_WB); estLine(D.est.t, ee(:, j)); end
    if ref, er = euler(D.run.body_ref.q_now); cmdLine(D.run.body_ref.t, er(:, j)); end
    tag(rpy{j}, 'deg');
    nexttile(tl, 6 + j); truth(D, D.G.v_WB(:, j)); est(D, 'v_WB', j, 1);
    if ref, cmdLine(D.run.body_ref.t, D.run.body_ref.v_now(:, j)); end
    tag(['velocity ' xyz(j)], 'm/s');
    nexttile(tl, 9 + j); truth(D, rad2deg(D.G.w_B(:, j))); est(D, 'w_B', j, 180 / pi);
    tag(['angular rate ' xyz(j) ' (body)'], 'deg/s');
end
key(tl, D.hasEst, ref, 'estimate', 'reference');
end

function plotLegAngles(D), legGrid(D, 'Leg joint angles', 'q', 'q_des', 'deg', 180 / pi); end
function plotLegSpeeds(D), legGrid(D, 'Leg joint speeds', 'qd', 'qd_des', 'rad/s', 1); end

function legGrid(D, name, f, fc, unit, k)
tl = layout(D, 4, 3, name);
for j = 1:12
    nexttile(tl, j); truth(D, k * D.G.(f)(:, j));
    if D.full, est(D, f, j, k); end
    cmdLine(D.run.cmd.t, k * D.run.cmd.(fc)(:, j));
    tag([D.leg{ceil(j / 3)} ' ' D.part{mod(j - 1, 3) + 1}], unit);
    fitY([k * D.G.(f)(:, j); NaN]);
end
key(tl, D.full, true, 'measured', 'commanded');
end

function plotArm(D)
tl = layout(D, 4, 3, 'Arm joint angles and speeds');
for j = 1:6
    nexttile(tl, j); truth(D, rad2deg(D.G.q(:, 12 + j)));
    if D.full, est(D, 'q', 12 + j, 180 / pi); end
    cmdLine(D.run.cmd.t, rad2deg(D.run.cmd.q_des(:, 12 + j)));
    tag(sprintf('arm joint %d angle', j), 'deg');
    nexttile(tl, 6 + j); truth(D, D.G.qd(:, 12 + j));
    if D.full, est(D, 'qd', 12 + j, 1); end
    cmdLine(D.run.cmd.t, D.run.cmd.qd_des(:, 12 + j));
    tag(sprintf('arm joint %d speed', j), 'rad/s');
    fitY(D.G.qd(:, 12 + j));
end
key(tl, D.full, true, 'measured', 'commanded');
end

function plotLegTorques(D)
tl = layout(D, 4, 3, 'Leg joint torques');
for j = 1:12
    nexttile(tl, j); torque(D, j);
    tag([D.leg{ceil(j / 3)} ' ' D.part{mod(j - 1, 3) + 1}], 'N m');
end
key(tl, false, true, '', 'commanded, before limits', 'applied', true);
end

function plotArmTorques(D)
tl = layout(D, 2, 3, 'Arm joint torques');
for j = 1:6
    nexttile(tl, j); torque(D, 12 + j);
    tag(sprintf('arm joint %d', j), 'N m');
end
key(tl, false, true, '', 'commanded, before limits', 'applied', true);
end

function torque(D, j)
a = D.run.gt.tau_applied(:, j);
truth(D, a);
cmdLine(D.run.cmd.t, D.tauCmd(:, j));              % on top: green leaves blue where the motor does not follow
fitY(a(D.t > D.t(1) + 0.1));
yline(D.lim(j) * [-1 1], ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1);   % seen only when the torque comes near
end

function plotFeet(D)
tl = layout(D, 4, 4, 'Feet');
F = D.run.gt.f_contact;
for i = 1:4
    nexttile(tl, i); truth(D, D.G.p_feet(:, 3, i));
    if D.full, estLine(D.est.t, D.est.p_feet(:, 3, i)); end
    tag([D.leg{i} ' height'], 'm');
    nexttile(tl, 4 + i); truth(D, F(:, 3, i));
    tag([D.leg{i} ' vertical force'], 'N');
    nexttile(tl, 8 + i); truth(D, double(D.G.contact(:, i)));
    if D.hasEst, estLine(D.est.t, double(D.est.contact(:, i))); end
    ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'air', 'ground'}); tag([D.leg{i} ' contact'], '');
    nexttile(tl, 12 + i); truth(D, D.run.gt.foot_slip(:, i));
    tag([D.leg{i} ' slip speed'], 'm/s');
end
key(tl, D.hasEst, false, 'estimate', '');
end

function plotHand(D)
tl = layout(D, 2, 3, 'Gripper position and speed');
xyz = 'xyz';
on = hasHandRef(D.run);
pe = zeros(0, 3); ve = zeros(0, 3);
if D.full, pe = D.est.p_tcp; ve = D.est.twist_tcp(D.est.t > D.t(1) + 0.1, :); end
for j = 1:3
    nexttile(tl, j); truth(D, D.G.p_tcp(:, j));
    if D.full, est(D, 'p_tcp', j, 1); end
    if on, cmdLine(D.run.ee_ref.t, D.run.ee_ref.p(:, j)); end
    tag(['position ' xyz(j)], 'm'); fitY([D.G.p_tcp(:, j); pe(:, j)]);
    nexttile(tl, 3 + j); truth(D, D.G.twist_tcp(:, j));
    if D.full, est(D, 'twist_tcp', j, 1); end
    if on, cmdLine(D.run.ee_ref.t, D.run.ee_ref.twist(:, j)); end
    tag(['velocity ' xyz(j)], 'm/s'); fitY([D.G.twist_tcp(D.t > D.t(1) + 0.1, j); ve(:, j)]);
end
key(tl, D.full, on, 'estimate', 'reference');
end

function plotCup(D)
C = D.run.gt.cup; E = D.run.cup_est; full = D.full;
tl = layout(D, 2, 3, 'Cup');
L = defaultParams().levels;
nexttile(tl, 1); w = metrics.waiterError(D.run);
plot(w.t, rad2deg(w.err), 'Color', blue(), 'LineWidth', 1.4); hold on
yline(rad2deg(L.waiter_max.must), ':', 'Must', 'Color', [0.4 0.4 0.4]); tag('angle error, force below 15 Hz (CUP-05)', 'deg');
nexttile(tl, 2); truth(D, rad2deg(C.waiter_err));
if full, estLine(E.t, rad2deg(E.waiter_err)); end
ylim([0 45]); tag('angle error, unfiltered', 'deg');
nexttile(tl, 3); truth(D, C.spill_margin_est);
if full, estLine(E.t, E.spill_margin_est); end
yline(0, ':', 'spill', 'Color', [0.4 0.4 0.4], 'LabelVerticalAlignment', 'bottom'); tag('spill margin', '');
nexttile(tl, 4); truth(D, 1e3 * C.wall_rise_est);
if full, estLine(E.t, 1e3 * E.wall_rise_est); end
tag('water rise at the wall', 'mm');
ax = 'xy';
for j = 1:2
    nexttile(tl, 4 + j); truth(D, rad2deg(C.slosh_ang(:, j)));
    if full, estLine(E.t, rad2deg(E.slosh_ang(:, j))); end
    tag(['water swing about cup ' ax(j)], 'deg');
end
key(tl, full, false, 'estimate', '');
end

function plotBall(D)
tl = layout(D, 2, 3, 'Ball');
B = D.run.ball; on = double(B.tracking); on(on == 0) = NaN; xyz = 'xyz';
for j = 1:3
    nexttile(tl, j); truth(D, D.run.gt.p_ball(:, j)); estLine(B.t, B.p(:, j) .* on); tag(['position ' xyz(j)], 'm');
    nexttile(tl, 3 + j); truth(D, D.run.gt.v_ball(:, j)); estLine(B.t, B.v(:, j) .* on); tag(['velocity ' xyz(j)], 'm/s');
end
key(tl, true, false, 'estimate', '');
end

function plotError(D)
e = metrics.stateError(D.Ge, D.est);
tl = layout(D, 3, 3, sprintf('Estimate minus ground truth: velocity %.1f cm/s RMS, roll and pitch %.2f deg RMS, yaw %.2f deg at the end', ...
    100 * e.rmseVel, rad2deg(e.rmseRollPitch), rad2deg(e.yawDrift)));
P = D.est.P_base_diag; s3 = 3 * sqrt(max(P, 0));
S = {100 * e.dp, 100 * s3(:, 1:3), 'position', 'cm', {'x', 'y', 'z'}
     rad2deg(e.dth), rad2deg(s3(:, 4:6)), '', 'deg', {'roll', 'pitch', 'yaw'}
     100 * e.dv, 100 * s3(:, 7:9), 'velocity', 'cm/s', {'x', 'y', 'z'}};
use = e.t > e.t(1) + 0.5;
for r = 1:3
    for j = 1:3
        nexttile(tl, 3 * (r - 1) + j); hold on
        b = S{r, 2}(:, j);
        fill([e.t; flipud(e.t)], [b; flipud(-b)], [0.88 0.88 0.88], 'EdgeColor', 'none');
        plot(e.t, S{r, 1}(:, j), 'Color', orange(), 'LineWidth', 1.2);
        tag(strtrim([S{r, 3} ' ' S{r, 5}{j}]), S{r, 4});
        m = max([abs(S{r, 1}(use, j)); b(use)]); if m > 0, ylim(1.15 * m * [-1 1]); end
    end
end
h = [plot(nan, nan, 'Color', orange(), 'LineWidth', 1.6), fill(nan, nan, [0.88 0.88 0.88], 'EdgeColor', 'none')];
lg = legend(h, {'error', 'filter''s own 3-sigma band'}, 'Orientation', 'horizontal', 'Box', 'off');
lg.Layout.Tile = 'south';
end

% --- tracking errors: commanded minus ground truth ---------------------------
function plotBaseErr(D)
tl = layout(D, 3, 3, 'Body tracking error: reference minus ground truth');
R = D.run.body_ref; xyz = 'xyz'; rpy = {'roll', 'pitch', 'yaw'};
ang = euler(R.q_now) - at(D, euler(D.G.q_WB), R.t);
ang = mod(ang + 180, 360) - 180;
for j = 1:3
    nexttile(tl, j); errLine(R.t, 100 * (R.p_now(:, j) - at(D, D.G.p_WB(:, j), R.t)), ['position ' xyz(j)], 'cm');
    nexttile(tl, 3 + j); errLine(R.t, ang(:, j), rpy{j}, 'deg');
    nexttile(tl, 6 + j); errLine(R.t, 100 * (R.v_now(:, j) - at(D, D.G.v_WB(:, j), R.t)), ['velocity ' xyz(j)], 'cm/s');
end
end

function plotLegAnglesErr(D)
legErr(D, 'Leg joint angle error: commanded minus ground truth', rad2deg(D.run.cmd.q_des - at(D, D.G.q, D.run.cmd.t)), 'deg');
end

function plotLegSpeedsErr(D)
legErr(D, 'Leg joint speed error: commanded minus ground truth', D.run.cmd.qd_des - at(D, D.G.qd, D.run.cmd.t), 'rad/s');
end

function plotLegTorquesErr(D)
legErr(D, 'Leg joint torque error: commanded (before limits) minus applied', D.tauCmd - at(D, D.run.gt.tau_applied, D.run.cmd.t), 'N m');
end

function legErr(D, name, e, unit)
tl = layout(D, 4, 3, name);
for j = 1:12
    nexttile(tl, j); errLine(D.run.cmd.t, e(:, j), [D.leg{ceil(j / 3)} ' ' D.part{mod(j - 1, 3) + 1}], unit);
end
end

function plotArmErr(D)
tl = layout(D, 4, 3, 'Arm joint errors: commanded minus ground truth');
C = D.run.cmd;
ea = rad2deg(C.q_des - at(D, D.G.q, C.t)); es = C.qd_des - at(D, D.G.qd, C.t);
for j = 1:6
    nexttile(tl, j); errLine(C.t, ea(:, 12 + j), sprintf('arm joint %d angle', j), 'deg');
    nexttile(tl, 6 + j); errLine(C.t, es(:, 12 + j), sprintf('arm joint %d speed', j), 'rad/s');
end
end

function plotArmTorquesErr(D)
tl = layout(D, 2, 3, 'Arm joint torque error: commanded (before limits) minus applied');
e = D.tauCmd - at(D, D.run.gt.tau_applied, D.run.cmd.t);
for j = 1:6
    nexttile(tl, j); errLine(D.run.cmd.t, e(:, 12 + j), sprintf('arm joint %d', j), 'N m');
end
end

function plotHandErr(D)
tl = layout(D, 2, 3, 'Gripper tracking error: reference minus ground truth');
R = D.run.ee_ref; xyz = 'xyz';
on = double(any(R.p ~= 0, 2)); on(on == 0) = NaN;      % no reference yet: no error
for j = 1:3
    nexttile(tl, j); errLine(R.t, 100 * on .* (R.p(:, j) - at(D, D.G.p_tcp(:, j), R.t)), ['position ' xyz(j)], 'cm');
    nexttile(tl, 3 + j); errLine(R.t, 100 * on .* (R.twist(:, j) - at(D, D.G.twist_tcp(:, j), R.t)), ['velocity ' xyz(j)], 'cm/s');
end
end

function y = at(D, x, t)
% Ground truth at the sample times of the command.
y = interp1(D.t(:), x, t(:), 'linear', 'extrap');
end

function on = hasHandRef(run)
on = isfield(run, 'ee_ref') && any(run.ee_ref.p(:) ~= 0);
end

function errLine(t, e, name, unit)
yline(0, 'Color', [0.6 0.6 0.6]); hold on
plot(t, e, 'Color', violet(), 'LineWidth', 1);
use = e(t > t(1) + 0.1 & ~isnan(e));                  % without the start transient
if isempty(use), tag(name, unit); return, end
tag(sprintf('%s: RMS %.2g, max %.2g', name, rms(use), max(abs(use))), unit);
m = max(abs(use)); typical = prctile(abs(use), 99.8);
if m > 2 * typical, m = typical; end                  % rare spikes (foot impacts) may leave the plot
if m > 0, ylim(1.15 * m * [-1 1]); end
end

function zoomTo(ax, T, D)
% Show only T, fit each axis to what is visible, shade the swing of the leg
% named in the title (other plots: dotted lines at every touchdown).
st = [];
if isfield(D.run, 'gait')
    st = interp1(D.run.gait.t(:), double(D.run.gait.stance), D.t(:), 'previous', 'extrap') > 0.5;
end
xlim(ax(1), T);
for a = reshape(ax, 1, [])
    lo = inf; hi = -inf;
    for l = findobj(a, 'Type', 'line')'
        x = l.XData; y = l.YData(x >= T(1) & x <= T(2));
        if any(isfinite(y)), lo = min(lo, min(y)); hi = max(hi, max(y)); end
    end
    if isfinite(lo) && hi > lo && isempty(a.YTickLabel(strcmp(a.YTickLabel, 'air')))
        ylim(a, [lo hi] + 0.08 * (hi - lo) * [-1 1]);
    end
    name = extractBefore([char(a.Title.String) ': RMS '], ': RMS ');
    if ~strcmp(name, a.Title.String)                  % tracking error: numbers of this window
        l = findobj(a, 'Type', 'line'); y = l(1).YData(l(1).XData >= T(1) & l(1).XData <= T(2)); y = y(isfinite(y));
        if ~isempty(y), a.Title.String = sprintf('%s: RMS %.2g, max %.2g', name, rms(y), max(abs(y))); end
    end
    if isempty(st), continue, end
    hold(a, 'on');
    leg = find(cellfun(@(n) startsWith(a.Title.String, [n ' ']), D.leg), 1);
    if isempty(leg)
        for i = 1:4
            td = D.t(find(st(2:end, i) & ~st(1:end-1, i)) + 1);
            for x = reshape(td(td > T(1) & td < T(2)), 1, [])
                xline(a, x, ':', 'Color', [0.55 0.55 0.55], 'HandleVisibility', 'off');
            end
        end
    else
        up = D.t(find(~st(2:end, leg) & st(1:end-1, leg)) + 1);
        for x = reshape(up(up < T(2)), 1, [])
            dn = D.t(find(D.t(:) > x & st(:, leg), 1));
            if ~isempty(dn) && dn > T(1)
                xregion(a, x, dn, 'FaceColor', [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'HandleVisibility', 'off');
            end
        end
    end
end
end

% --- drawing ---------------------------------------------------------------
function tl = layout(D, m, n, name)
tl = tiledlayout(m, n, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, name, 'FontWeight', 'bold', 'FontSize', 13);
subtitle(tl, [D.title ' (' D.note ')'], 'Interpreter', 'none', 'FontSize', 9, 'Color', [0.4 0.4 0.4]);
xlabel(tl, 'time (s)', 'FontSize', 10);
end

function truth(D, y)
plot(D.t, y, 'Color', blue(), 'LineWidth', 1.6); hold on
end

function est(D, f, j, k)
if D.hasEst, estLine(D.est.t, k * D.est.(f)(:, j)); end
end

function estLine(t, y)
plot(t, y, 'Color', orange(), 'LineWidth', 1);
end

function cmdLine(t, y)
plot(t, y, 'Color', green(), 'LineWidth', 0.8); hold on
end

function tag(name, unit)
title(name, 'FontWeight', 'normal', 'FontSize', 10);
if ~isempty(unit), ylabel(unit, 'FontSize', 9); end
grid on; box off
set(gca, 'GridAlpha', 0.12, 'FontSize', 8);
end

function fitY(y)
% Axis range from the measured signal: command spikes may leave the plot.
a = min(y); b = max(y);
if b > a, ylim([a b] + 0.12 * (b - a) * [-1 1]); end
end

function key(tl, hasEst, hasCmd, estName, cmdName, truthName, limits) %#ok<INUSL>
if nargin < 6, truthName = 'ground truth'; end
h = plot(nan, nan, 'Color', blue(), 'LineWidth', 1.6); n = {truthName};
if hasEst, h(end + 1) = plot(nan, nan, 'Color', orange(), 'LineWidth', 1.6); n{end + 1} = estName; end
if hasCmd, h(end + 1) = plot(nan, nan, 'Color', green(), 'LineWidth', 1.6); n{end + 1} = cmdName; end
if nargin > 6 && limits, h(end + 1) = plot(nan, nan, ':', 'Color', [0.4 0.4 0.4]); n{end + 1} = 'motor limit'; end
lg = legend(h, n, 'Orientation', 'horizontal', 'Box', 'off');
lg.Layout.Tile = 'south';
end

function c = blue(), c = [37 125 224] / 255; end
function c = orange(), c = [244 114 48] / 255; end
function c = violet(), c = [74 58 167] / 255; end
function c = green(), c = [0 184 148] / 255; end

function e = euler(q)
% Roll, pitch, yaw in deg from [w x y z], yaw without jumps.
w = q(:, 1); x = q(:, 2); y = q(:, 3); z = q(:, 4);
e = [atan2(2 * (w .* x + y .* z), 1 - 2 * (x.^2 + y.^2)), asin(max(min(2 * (w .* y - z .* x), 1), -1)), ...
    unwrap(atan2(2 * (w .* z + x .* y), 1 - 2 * (y.^2 + z.^2)))];
e = rad2deg(e);
end
