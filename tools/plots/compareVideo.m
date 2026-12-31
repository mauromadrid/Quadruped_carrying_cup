function out = compareVideo(direction, fileW, fileL, opts)
%COMPAREVIDEO Controller W and the learned legs L side by side on the same stairs, started together.
%   compareVideo('up', fileW, fileL)     climb; 'down' the way down backward (saved runs, openRun)
%   compareVideo(.., 'Fps', 25, 'Speed', 1)   frames per second of the video, playback speed
%   compareVideo(.., 'Frame', 3)         one picture 3 s after the start instead of a video
%   Red arrows: force of the ground on each foot (1 m = 1500 N). Below each robot, at the same moment: vertical force
%   of each foot with the limits controller W keeps, and the largest torque of each joint type as a share of the motor
%   limit. The robot that is done first stands still in the picture until the other one is done too.
arguments
    direction (1,:) char {mustBeMember(direction, {'up', 'down'})}
    fileW (1,:) char
    fileL (1,:) char
    opts.X (1,2) double = [0.65 2.75]      % m, base position: the stretch on the stairs, as in compareLegs
    opts.Fps (1,1) double {mustBePositive} = 25
    opts.Speed (1,1) double {mustBePositive} = 1
    opts.Frame (1,:) double = []
    opts.Out (1,:) char = ''
end
folder = fullfile(projectRoot(), 'results', 'compare'); if ~isfolder(folder), mkdir(folder); end
lead = 0.8; tail = 1.2; files = {fileW, fileL}; name = {'Controller W', 'Learned legs (L)'};
col = [0.145 0.490 0.878; 0.957 0.447 0.188]; ink = [0.098 0.098 0.098]; grey = [0.4 0.4 0.4];
P = plantParams(); lim = P.motor.tau_max(1:3)'; C = controlWParams();
fig = figure('Position', [20 20 1280 720], 'Color', 'w', 'Visible', 'off', 'MenuBar', 'none', 'ToolBar', 'none'); theme(fig, 'light');
enableLegacyExplorationModes(fig);          % else rigidBodyTree/show stops at the axes toolbar
word = struct('up', 'Climbing the stairs with a cup of water', 'down', 'Walking down backward with a cup of water').(direction);
annotation(fig, 'textbox', [0 0.945 1 0.05], 'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 15, 'FontWeight', 'bold', 'Color', ink, 'String', word);
rb = b2z1Tree('floating'); rb.DataFormat = 'column'; [~, idx] = treeJointIndex(rb);
for c = 2:-1:1
    [run, info] = openRun(pick(files{c})); g = run.gt; t = double(g.t(:)); x = double(g.state.p_WB(:, 1)); sc = run.scenario;
    if strcmp(direction, 'up'), i0 = find(x > opts.X(1), 1); i1 = i0 + find(x(i0:end) > opts.X(2), 1) - 1;
    else, i0 = find(x > opts.X(2), 1, 'last'); i1 = i0 + find(x(i0:end) < opts.X(1), 1) - 1; end
    A = struct('t', t - t(i0), 'dur', t(i1) - t(i0), 'q', double(g.state.q), 'p', double(g.state.p_WB), 'Q', double(g.state.q_WB), 'tcp', double(g.state.p_tcp), 'feet', double(g.state.p_feet), 'f', double(g.f_contact), ...
        'tau', abs(double(g.tau_applied(:, 1:12))), 'rise', 1e3 * double(g.cup.wall_rise_est(:)), 'seed', info.cfg.seed);
    x0 = 0.5 * (c - 1); ax = axes(uipanel(fig, 'Position', [x0 0.30 0.5 0.60], 'BorderType', 'none', 'BackgroundColor', 'w'), 'Position', [0 0 1 1]);
    hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off'); ax.Clipping = 'off'; camproj(ax, 'perspective'); ax.Toolbar.Visible = 'off';
    drawStairs(ax, envGeometry('S17', 6, double(sc.riser_dh(1, :))', double(sc.tread_dd(1, :))')); A.ax = ax; A.trunk = robotTrunk(ax); material(ax, 'dull');
    [X, Y, Z] = cylinder([0.035 0.04], 24); A.cupXYZ = {X, Y, 0.1 * Z}; A.cup = surf(ax, X, Y, Z, 'FaceColor', [0.1 0.45 0.85], 'EdgeColor', 'none');
    A.arrow = quiver3(ax, zeros(1, 4), zeros(1, 4), zeros(1, 4), zeros(1, 4), zeros(1, 4), zeros(1, 4), 'off', 'Color', [0.86 0.24 0.24], 'LineWidth', 2.5, 'MaxHeadSize', 0.4);
    A.head = annotation(fig, 'textbox', [x0 0.895 0.5 0.05], 'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 13, 'FontWeight', 'bold', 'Color', ink);
    a = axes(fig, 'Position', [x0 + 0.05 0.065 0.21 0.20]); A.b1 = bar(a, zeros(1, 4), 0.6, 'FaceColor', col(c, :), 'EdgeColor', 'none'); style(a, {'FR', 'FL', 'RR', 'RL'}, [0 1400], 'Vertical force per foot (N)');
    a2 = axes(fig, 'Position', [x0 + 0.30 0.065 0.17 0.20]); A.b2 = bar(a2, zeros(1, 3), 0.55, 'FaceColor', col(c, :), 'EdgeColor', 'none'); style(a2, {'hip', 'thigh', 'calf'}, [0 115], 'Largest torque (% of motor limit)');
    yline(a2, 100, '--', 'Color', ink, 'LineWidth', 1.2);
    if c == 1
        yline(a, C.mpc.fz_max, '--', 'plan: 900 N', 'Color', ink, 'FontSize', 8); yline(a, C.qp.fz_max, '--', 'limit: 1200 N', 'Color', ink, 'FontSize', 8);
        yline(a2, 100 * C.qp.tau_margin, '--', 'Color', col(1, :), 'LineWidth', 1.2);
    end
    S(c) = A; %#ok<AGROW>
end
T = -lead:opts.Speed / opts.Fps:max([S.dur]) + tail;
if ~isempty(opts.Frame), T = opts.Frame; end
out = opts.Out; ext = {'.mp4', '.png'}; if isempty(out), out = fullfile(folder, sprintf('%s_seed%d%s', direction, S(1).seed, ext{1 + ~isempty(opts.Frame)})); end
if isempty(opts.Frame), v = VideoWriter(out, 'MPEG-4'); v.FrameRate = opts.Fps; v.Quality = 92; open(v); closer = onCleanup(@() close(v)); end
for tn = T
    for c = 1:2, A = S(c); tk = min(tn, A.dur + 0.2);
        if isscalar(T) || tn - opts.Speed / opts.Fps < A.dur + 0.2, robot(rb, idx, A, find(A.t >= tk, 1), lim); end
        if tn > A.dur, A.head.String = sprintf('%s: done after %.1f s', name{c}, A.dur); else, A.head.String = sprintf('%s: %.1f s', name{c}, max(tn, 0)); end
    end
    drawnow;
    if isempty(opts.Frame), writeVideo(v, getframe(fig)); else, exportapp(fig, out); end
end
close(fig); fprintf('compareVideo: %s\n', out);
end

function robot(rb, idx, A, k, lim)
q = homeConfiguration(rb); q(1:7) = [A.Q(k, :)'; A.p(k, :)']; q(idx) = A.q(k, 1:numel(idx))';
show(rb, q, 'Parent', A.ax, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off', 'Visuals', 'on');
w = A.Q(k, :); w = w / norm(w); H = eye(4); H(1:3, 1:3) = quat2rotm(w); H(1:3, 4) = A.p(k, :)'; A.trunk.Matrix = H;
set(A.cup, 'XData', A.cupXYZ{1} + A.tcp(k, 1), 'YData', A.cupXYZ{2} + A.tcp(k, 2), 'ZData', A.cupXYZ{3} + A.tcp(k, 3));
j = max(k - 10, 1):k; F = squeeze(mean(A.f(j, :, :), 1)); P = squeeze(A.feet(k, :, :));      % mean of the last 20 ms
set(A.arrow, 'XData', P(1, :), 'YData', P(2, :) - 0.06, 'ZData', P(3, :), 'UData', F(1, :) / 1500, 'VData', F(2, :) / 1500, 'WData', F(3, :) / 1500);
A.b1.YData = F(3, :); m = reshape(mean(A.tau(j, :), 1), 3, 4); A.b2.YData = 100 * max(m, [], 2)' ./ lim;
set(A.ax, 'CameraUpVector', [0 0 1], 'CameraTarget', [1.7 0 1.15], 'CameraPosition', [1.2 -8 2.65], 'CameraViewAngle', 20);      % show moves the camera
delete(findobj(A.ax, 'Type', 'light')); camlight(A.ax, 'headlight'); camlight(A.ax, 40, 60);
end

function style(a, lab, yl, ttl)
set(a, 'XTick', 1:numel(lab), 'XTickLabel', lab, 'FontSize', 9, 'XColor', [0.4 0.4 0.4], 'YColor', [0.4 0.4 0.4], 'YGrid', 'on', 'GridColor', [0.9 0.9 0.9], 'GridAlpha', 1, 'Layer', 'bottom'); box(a, 'off'); ylim(a, yl);
title(a, ttl, 'FontSize', 10, 'FontWeight', 'normal', 'Color', [0.098 0.098 0.098]); a.Toolbar.Visible = 'off';
end

function f = pick(f)
if isfile(f), return, end
d = dir(fullfile(projectRoot(), 'results', 'runs', ['*' f '*.mat'])); assert(isscalar(d), '%d runs match %s', numel(d), f); f = fullfile(d.folder, d.name);
end
