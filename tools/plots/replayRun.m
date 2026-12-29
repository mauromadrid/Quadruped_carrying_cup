function out = replayRun(which, opts)
%REPLAYRUN 3-D replay of a saved run: robot, stairs, cup, both lidars, camera view.
%   replayRun                        the newest saved run, as a video
%   replayRun('S17_up')              the newest run whose file name contains the text
%   replayRun(file)                  that file (openRun('list') shows what is there)
%   replayRun(.., 'Time', [5 20])    only these seconds
%   replayRun(.., 'Frame', 14)       one picture at this time instead of a video
%   replayRun(.., 'Fps', 10)         frames per second of the video (simulated time)
%   replayRun(.., 'Speed', 1)        playback speed, 2 = twice as fast as real time
%   replayRun(.., 'Out', file)       default results/videos/<run>.mp4 (or _<t>s.png)
%
%   Panels: a chase view of the robot with the stairs as they really are (ground
%   truth), the points of the last second of both lidars (front orange, rear
%   blue) and the stairs the robot detected (red); what the body stereo camera
%   sees from its own pose; the cup's spill margin. In a pick-up run, also the
%   table tennis run the table, the ball with its trail and the paddle (no
%   lidar points), and the ball's height instead of the spill margin. In a pick-up run, also the
%   pedestal, with the cup standing on it until the hand grasps it. Raw lidar frames are not
%   logged (size), so the points are computed again from the logged robot
%   state with the plant's own lidar model (plantLidarFrames), without the
%   range noise.
arguments
    which (1,:) char = ''
    opts.Time (1,:) double = []
    opts.Frame (1,:) double = []
    opts.Fps (1,1) double {mustBePositive} = 10
    opts.Speed (1,1) double {mustBePositive} = 1
    opts.Out (1,:) char = ''
    opts.Visible (1,1) logical = false
end
[run, info, ~, file] = openRun(which);
[~, base] = fileparts(file);
S = scene(run, info, base, opts.Visible);
g = run.gt; tg = double(g.t(:));
if ~isempty(opts.Frame)
    draw(S, run, opts.Frame);
    out = opts.Out;
    if isempty(out), out = outFile(base, sprintf('_%gs.png', opts.Frame)); end
    exportapp(S.fig, out);                       % exportgraphics refuses a figure with panels
else
    tw = opts.Time;
    if isempty(tw), tw = [max(tg(1), 1) tg(end)]; end
    out = opts.Out;
    if isempty(out), out = outFile(base, '.mp4'); end
    v = VideoWriter(out, 'MPEG-4');
    v.FrameRate = opts.Fps * opts.Speed;
    v.Quality = 90;
    open(v);
    closer = onCleanup(@() close(v));
    for t = tw(1):1 / opts.Fps:tw(2)
        draw(S, run, t);
        writeVideo(v, getframe(S.fig));
    end
end
if ~opts.Visible, close(S.fig); end
fprintf('replayRun: %s\n', out);
end

% -------------------------------------------------------------------------
function S = scene(run, info, base, visible)
p = defaultParams();
env = info.cfg.env;
P = plantParams(env);
sc = run.scenario;
P.env = envGeometry(env, P.env_n_max, double(sc.riser_dh(1, :))', double(sc.tread_dd(1, :))');
P.tab = [isfield(sc, 'launch_count') && double(sc.launch_count(1)) > 0, double(sc.start_pose(1, 3)) + p.table.h];     % table of the fun task (plantLidarFrames)
S.P = P; S.p = p; S.E = P.env;
S.rb = b2z1Tree('floating');
S.rb.DataFormat = 'column';
[S.jn, S.idx] = jointIndex(S.rb);
S.col = [0.90 0.50 0.05; 0.10 0.45 0.85];          % front, rear lidar
% 1280 x 720 points: at 125 % display scaling a 1600 x 900 figure did not fit
% the screen and the right-hand panels were cut off in the video
S.fig = figure('Position', [20 20 1280 720], 'Color', 'w', 'Visible', onOff(visible), 'Name', base, ...
    'MenuBar', 'none', 'ToolBar', 'none');
theme(S.fig, 'light');
enableLegacyExplorationModes(S.fig);          % else rigidBodyTree/show stops at the axes toolbar
pan = @(r) uipanel(S.fig, 'Position', r, 'BorderType', 'none', 'BackgroundColor', 'w');
S.main = axes(S.fig, 'Position', [0 0.06 0.645 0.88]);        % rigidBodyTree/show needs a figure parent
S.cam = axes(pan([0.655 0.42 0.345 0.5]), 'Position', [0 0 1 1]);   % panels cover the chase view's overflow
S.trace = axes(pan([0.655 0 0.345 0.41]), 'Position', [0.1 0.22 0.86 0.68]);
S.title = annotation(S.fig, 'textbox', [0.01 0.94 0.63 0.05], 'String', '', 'EdgeColor', 'none', 'FontSize', 13, 'FontWeight', 'bold');
% the body camera looks 40 deg up and sees only sky away from the ball game:
% then the panel shows the robot from the side instead
S.tennis = isfield(info.cfg, 'launch') && info.cfg.launch.n > 0;
S.tPlay = -inf;                              % the game starts (mission: after the stairs, run.mission.mode)
mission = S.tennis && isfield(info.cfg, 'cupPick') && info.cfg.cupPick;
if mission
    ip = find(double(run.mission.mode(:)) == 10, 1);     % TABLE_TENNIS
    S.tPlay = inf; if ~isempty(ip), S.tPlay = double(run.mission.t(ip)); end
end
S.side = mission || ~(S.tennis || (isfield(info.cfg, 'ballDrop') && isfinite(info.cfg.ballDrop)));
camTitle = sprintf('Body camera (pitched %.0f deg up, for the ball game)', rad2deg(p.sensors.stereo.pitch_up));
if S.side, camTitle = 'Side view'; end
annotation(S.fig, 'textbox', [0.655 0.925 0.345 0.05], 'String', camTitle, 'EdgeColor', 'none', 'FontSize', 12, 'FontWeight', 'bold');
txt = 'Lidar points of the last second: front lidar orange, rear lidar blue. Stairs the robot detected: red lines. Stairs: ground truth.';
if S.tennis, txt = 'Ball drawn at twice its size, with its path of the last 0.4 s.'; end
annotation(S.fig, 'textbox', [0.01 0.005 0.63 0.05], 'EdgeColor', 'none', 'FontSize', 11, 'String', txt);
for ax = [S.main S.cam]
    hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off'); ax.Clipping = 'off';
    camproj(ax, 'perspective'); ax.CameraUpVector = [0 0 1];
    stairs3(ax, S.E);
end
S.pick = isfield(info.cfg, 'cupPick') && info.cfg.cupPick && isfield(sc, 'pedestal_pose');
if S.pick                                    % pedestal of the pick-up (CUP-08), turned by its yaw
    pp = double(sc.pedestal_pose(:))'; d = p.pedestal.size / 2;
    Rz = [cos(pp(4)) -sin(pp(4)); sin(pp(4)) cos(pp(4))];
    xy = (Rz * [-d(1) d(1) d(1) -d(1); -d(2) -d(2) d(2) d(2)])' + pp(1:2);
    v = [xy zeros(4, 1); xy pp(3) * ones(4, 1)];
    for ax = [S.main S.cam]
        patch('Parent', ax, 'Vertices', v, 'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
            'FaceColor', [0.72 0.62 0.50], 'EdgeColor', [0.45 0.40 0.35], 'FaceLighting', 'flat');
    end
end
S.hold = isfield(info.cfg, 'paddleHeld') && info.cfg.paddleHeld;
if S.tennis || S.hold
    [X, Y, Z] = sphere(16); S.ballXYZ = {X * 2 * p.ball.r, Y * 2 * p.ball.r, Z * 2 * p.ball.r};
    for ax = [S.main S.cam]
        if S.tennis
            G = p.table; z0 = double(sc.start_pose(1, 3)) + G.h; w0 = ax;
            if ~mission && abs(double(sc.start_pose(1, 4))) < pi / 2, G.frame = [0 0 0]; end     % older runs: table ahead of the start
            [Rf, ff] = playFrame(G); S.Rf = Rf; S.ff = ff;
            ax = hgtransform('Parent', w0, 'Matrix', [Rf ff; 0 0 0 1]);
            box3(ax, [G.x0 + G.len / 2, G.y0, z0 - 0.015], [G.len, G.width, 0.03], [0.10 0.35 0.30]);
            box3(ax, [G.x0 + G.len / 2, G.y0, z0 + G.net / 2], [0.01, G.width, G.net], [0.95 0.95 0.95]);
            for lx = [0.15, G.len - 0.15], for ly = [-0.6 0.6]
                box3(ax, [G.x0 + lx, G.y0 + ly, (z0 - 0.03) / 2], [0.05 0.05 z0 - 0.03], [0.35 0.35 0.35]);
            end, end
            nz = [G.x0; G.y0; z0] + p.launcher.p(:);
            box3(ax, nz' + [0.12 0 0], [0.2 0.1 0.1], [0.25 0.25 0.28]);
            ax = w0;
            if mission                             % the paddle's stand
                sp = p.paddle.stand; box3(ax, [sp(1:2), (sp(3) - 0.05) / 2], [0.12 0.12 sp(3) - 0.05], [0.72 0.62 0.50]);
            end
        end
        S.ball(ax == [S.main S.cam]) = surf(ax, X, Y, Z, 'FaceColor', [1 0.55 0], 'EdgeColor', 'none');
        S.trail(ax == [S.main S.cam]) = plot3(ax, NaN, NaN, NaN, 'Color', [1 0.55 0], 'LineWidth', 1.8);
        S.pad(ax == [S.main S.cam]) = patch('Parent', ax, 'XData', NaN, 'YData', NaN, 'ZData', NaN, 'FaceColor', [0.75 0.1 0.1], 'EdgeColor', [0.3 0 0]);
    end
end
S.cup = gobjects(1, 2); S.pts = gobjects(1, 2);
[X, Y, Z] = cylinder([0.035 0.04], 24);
S.cupXYZ = {X, Y, Z * 0.1};
for j = 1:2
    ax = [S.main S.cam];
    S.cup(j) = surf(ax(j), X, Y, Z, 'FaceColor', [0.1 0.45 0.85], 'EdgeColor', 'none', 'Visible', 'off');
    S.pts(j) = scatter3(ax(j), NaN, NaN, NaN, 5, [0 0 0], 'filled');
end
S.trunk = trunk(S.main);
material(S.main, 'dull');
if S.side
    S.pts(2).Visible = 'off';              % the side view shows the robot and the true stairs only
    S.trunk2 = trunk(S.cam);
    camproj(S.cam, 'orthographic');
    material(S.cam, 'dull');
end
tg = double(run.gt.t(:));
ok = tg > 0.5;
m = double(run.gt.cup.spill_margin_est(:));
S.hasCup = S.pick || (isfield(info.cfg, 'cupHeld') && info.cfg.cupHeld);   % the estimate reads 1 without a cup too
if S.hasCup && any(abs(m(ok)) > 0)
    plot(S.trace, tg(ok), m(ok), 'Color', [0.1 0.45 0.85], 'LineWidth', 1.6);
    yline(S.trace, 0, 'Color', [0.8 0.1 0.1], 'Label', 'spills', 'LabelHorizontalAlignment', 'left');
    ylim(S.trace, [-0.1 1.05]); title(S.trace, 'Spill margin (1 calm, 0 spills)', 'FontWeight', 'normal');
elseif S.tennis
    plot(S.trace, tg, double(run.gt.p_ball(:, 3)), 'Color', [1 0.55 0], 'LineWidth', 1.4);
    r = metrics.ballReturns(run, 'CheckFall', false);
    title(S.trace, sprintf('Ball height (m): %d of %d returned', nnz(r.returned), r.n), 'FontWeight', 'normal');
else
    title(S.trace, 'No cup in this run', 'FontWeight', 'normal');
end
hold(S.trace, 'on'); grid(S.trace, 'on'); xlabel(S.trace, 'time (s)'); xlim(S.trace, [tg(1) tg(end)]);
S.cam.Toolbar.Visible = 'off'; S.trace.Toolbar.Visible = 'off'; S.main.Toolbar.Visible = 'off';
S.cursor = xline(S.trace, tg(1), 'Color', [0.3 0.3 0.3], 'LineWidth', 1.2);
S.name = strrep(base, '_', ' ');
end

function draw(S, run, t)
g = run.gt; tg = double(g.t(:));
k = find(tg >= t, 1); if isempty(k), k = numel(tg); end
st = stateAt(g, k);
q = homeConfiguration(S.rb);
q(1:7) = [st.q_WB; st.p_WB];                       % floating joint: quaternion [w x y z], position
q(S.idx) = st.q(1:numel(S.idx));
show(S.rb, q, 'Parent', S.main, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off', 'Visuals', 'on');
R = quatToR(st.q_WB);
H = eye(4); H(1:3, 1:3) = R; H(1:3, 4) = st.p_WB; S.trunk.Matrix = H;
if S.side
    show(S.rb, q, 'Parent', S.cam, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off', 'Visuals', 'on');
    S.trunk2.Matrix = H;
end
% lidar points of the last second, coloured per lidar
W = []; id = [];
for fr = max(1, round(t * 10) - 9):round(t * 10) * (~S.tennis || t < S.tPlay)
    kf = find(tg >= fr / 10, 1); if isempty(kf), continue, end
    s = stateAt(g, kf);
    [lf, lr] = plantLidarFrames(struct('state', s), fr, S.P);
    RB = quatToR(s.q_WB);
    [pS, RS] = lidarPose(S.P.lid_f, s.p_WB, RB); W = [W; double(lf.points(1:lf.count, :)) * RS' + pS']; %#ok<AGROW>
    id = [id; ones(double(lf.count), 1)]; %#ok<AGROW>
    [pS, RS] = lidarPose(S.P.lid_r, s.p_WB, RB); W = [W; double(lr.points(1:lr.count, :)) * RS' + pS']; %#ok<AGROW>
    id = [id; 2 * ones(double(lr.count), 1)]; %#ok<AGROW>
end
if ~isempty(W)
    far = vecnorm(W - st.p_WB', 2, 2) > 0.75 | W(:, 3) < st.p_WB(3) - 0.35;   % not the robot itself
    W = W(far, :); id = id(far);
end
for j = 1:2
    if isempty(W), set(S.pts(j), 'XData', NaN, 'YData', NaN, 'ZData', NaN, 'CData', [0 0 0]); continue, end    % with the old colours the old points stayed
    set(S.pts(j), 'XData', W(:, 1), 'YData', W(:, 2), 'ZData', W(:, 3) + 0.004, 'CData', S.col(id, :));
end
if isfield(S, 'ball')
    pb = double(g.p_ball(k, :)); fly = double(g.ball_event(k)) > 0;
    tr = double(g.p_ball(max(1, find(tg >= t - 0.4, 1)):k, :));
    j0 = find(vecnorm(diff(tr), 2, 2) > 0.3, 1, 'last'); if ~isempty(j0), tr = tr(j0 + 1:end, :); end   % a new ball: no line to it
    Rt = quatToR(double(g.state.q_tcp(k, :))'); a = linspace(0, 2 * pi, 30); pt = st.p_tcp;
    if S.pick && double(g.state.held_object(k)) ~= 2, Rt = eye(3); pt = S.p.paddle.stand(1:3)'; end    % on its stand until picked up (ObjectId.PADDLE)
    c = pt + Rt * S.p.paddle.offset(:) + S.p.paddle.radius * (Rt(:, 1) * cos(a) + Rt(:, 2) * sin(a));
    for j = 1:2
        set(S.ball(j), 'XData', S.ballXYZ{1} + pb(1), 'YData', S.ballXYZ{2} + pb(2), 'ZData', S.ballXYZ{3} + pb(3), 'Visible', onOff(fly));
        set(S.trail(j), 'XData', tr(:, 1), 'YData', tr(:, 2), 'ZData', tr(:, 3), 'Visible', onOff(fly));
        set(S.pad(j), 'XData', c(1, :), 'YData', c(2, :), 'ZData', c(3, :));
    end
end
% stairs the robot detected
delete(findobj(S.main, 'Tag', 'detected'));
D = run.stairs; i = find(double(D.t(:)) <= t, 1, 'last');
if ~isempty(i) && D.detected(i)
    nz = reshape(double(D.nosing(i, :)), 3, 2, []);
    for j = 1:double(D.n_steps(i))
        plot3(S.main, nz(1, :, j), nz(2, :, j), nz(3, :, j) + 0.01, 'Color', [0.85 0.1 0.1], 'LineWidth', 3, 'Tag', 'detected');
    end
end
% cup, while it is held
held = S.hasCup && (isfield(g.cup, 'active') && g.cup.active(k) || any(abs(double(g.cup.spill_margin_est(k))) > 0));
c = st.p_tcp;
if S.pick && ~g.cup.active(k)              % pick-up run: the cup stands on the pedestal until grasped
    held = true;
    c = double(g.cup.p_cup(k, :))' - [0; 0; S.p.cup.grip_height];
end
for j = 1:2
    set(S.cup(j), 'XData', S.cupXYZ{1} + c(1), 'YData', S.cupXYZ{2} + c(2), 'ZData', S.cupXYZ{3} + c(3), 'Visible', onOff(held));
end
% chase view: behind and to the side of the walking direction
yaw = atan2(R(2, 1), R(1, 1));
a = S.main;
a.CameraTarget = st.p_WB' + [0 0 0.1];
a.CameraPosition = st.p_WB' + [-3.6 * cos(yaw) + 3.0 * sin(yaw), -3.6 * sin(yaw) - 3.0 * cos(yaw), 1.9];
a.CameraViewAngle = 30;
if S.tennis && t >= S.tPlay                % the whole table, from behind the robot's right shoulder
    a.CameraTarget = (S.ff + S.Rf * [1.3; 0.35; 0.75])';
    a.CameraPosition = (S.ff + S.Rf * [-2.6; -3.2; 2.3])';
    a.CameraViewAngle = 38;
end
b = S.cam;
if S.side
    % side view: from the robot's right, square to its heading, 2 m high
    b.CameraTarget = st.p_WB' + [0 0 -0.15];
    b.CameraPosition = st.p_WB' + [0 0 -0.15] + 6 * [sin(yaw), -cos(yaw), 0];
    b.CameraUpVector = [0 0 1];
    b.CameraViewAngle = 2 * atand(1.0 / 6);
else
    % body camera: from its own pose, axis along optical z, image up = -optical y
    [pc, Rc] = stereoPose(S.p.sensors.stereo);
    pw = st.p_WB + R * pc; Rw = R * Rc;
    b.CameraPosition = pw';
    b.CameraTarget = (pw + Rw(:, 3))';
    b.CameraUpVector = -Rw(:, 2)';
    b.CameraViewAngle = rad2deg(S.p.sensors.stereo.vfov);
end
delete(findobj([S.main S.cam], 'Type', 'light'));
camlight(S.main, 'headlight'); camlight(S.main, 40, 60); camlight(S.cam, 'headlight');
if S.side, camlight(S.cam, 40, 60); end
S.cursor.Value = t;
S.title.String = sprintf('%s,  t = %.1f s', S.name, t);
drawnow;
end

function T = trunk(ax)
% The floating tree carries the trunk's mass but not its mesh: copy the trunk
% patches of the fixed tree (those that stay put when the joints move) into a
% transform that follows the base.
rb = b2z1Tree('fixed'); rb.DataFormat = 'column';
f = figure('Visible', 'off'); a = axes(f);
q0 = homeConfiguration(rb);
show(rb, q0, 'Parent', a, 'Frames', 'off', 'PreservePlot', false);
p0 = findall(a, 'Type', 'patch'); v0 = arrayfun(@(h) mean(h.Vertices, 1), p0, 'UniformOutput', false);
show(rb, q0 + 0.3, 'Parent', a, 'Frames', 'off', 'PreservePlot', false);
p1 = findall(a, 'Type', 'patch'); v1 = arrayfun(@(h) mean(h.Vertices, 1), p1, 'UniformOutput', false);
T = hgtransform('Parent', ax);
for i = 1:min(numel(p0), numel(p1))
    if norm(v0{i} - v1{i}) < 1e-9
        copyobj(p1(i), T);
    end
end
close(f);
end

function s = stateAt(g, k)
s = struct('q', double(g.state.q(k, :))', 'p_WB', double(g.state.p_WB(k, :))', ...
    'q_WB', double(g.state.q_WB(k, :))', 'p_tcp', double(g.state.p_tcp(k, :))');
end

function [names, idx] = jointIndex(rb)
% Configuration index of each contract joint (b2z1JointMap order) in the floating tree.
names = b2z1JointMap();
jn = {}; pos = []; n = 0;
for b = 1:rb.NumBodies
    J = rb.Bodies{b}.Joint;
    switch J.Type
        case 'fixed', continue
        case 'floating', n = n + 7;
        otherwise, n = n + 1; jn{end + 1} = J.Name; pos(end + 1) = n; %#ok<AGROW>
    end
end
idx = zeros(numel(names), 1);
for j = 1:numel(names)
    m = find(strcmp(jn, names{j}));
    if ~isempty(m), idx(j) = pos(m); end
end
idx = idx(idx > 0);
end

function stairs3(ax, E)
box3(ax, [E.pos(1, 1:2) -0.02], [E.size(1, 1:2) 0.04], [0.90 0.91 0.93]);
for b = 2:E.n_steps + 1
    box3(ax, E.pos(b, :), E.size(b, :), [0.80 0.82 0.85] - 0.02 * mod(b, 2));
end
end

function box3(ax, c, s, col)
v = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] / 2 .* s + c;
patch('Parent', ax, 'Vertices', v, 'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
    'FaceColor', col, 'EdgeColor', [0.45 0.48 0.52], 'FaceLighting', 'flat');
end

function f = outFile(base, ext)
d = fullfile(projectRoot(), 'results', 'videos');
if ~isfolder(d), mkdir(d); end
f = fullfile(d, [base ext]);
end

function s = onOff(b)
s = 'off';
if b, s = 'on'; end
end
