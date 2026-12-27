function T = lidarCoverageStudy(opts)
%LIDARCOVERAGESTUDY Ground coverage of candidate lidar layouts, robot standing (SCN-01/02).
%   T = lidarCoverageStudy() ray-casts 50 frames (a 5 s scan) of each layout
%   against ENV-FLAT with the robot in its stand pose (legs, trunk and arm
%   occlude, as on the real robot) and reports the share of 5 cm ground
%   cells observed in the SCN-01 ring (0.5 to 5 m from the body centre) and
%   the SCN-02 near ring (robot footprint + 0.1 to 0.5 m). Writes
%   docs/analysis/lidar_coverage.csv and .png.
arguments
    opts.Frames (1,1) double = 50
    opts.Save (1,1) logical = true
end
p = defaultParams();
L = p.sensors.l2;
pB = [0; 0; 0.546];
RB = eye(3);
E = envGeometry('FLAT', 6);
qStand = p.robot.q_stand;
armB = armChainFK(qStand, zeros(3, 1), eye(3));   % arm points in the base frame (the arm holds its pose)
f = p.sensors.lid_f; r = p.sensors.lid_r;
lay = {};
for tilt = [0 15 25 35]
    f.pitch_down = deg2rad(tilt); r.pitch_down = deg2rad(tilt);
    lay(end+1, :) = {sprintf('front+rear, tilt %d deg', tilt), {f, r}, 0, 1}; %#ok<AGROW>
end
f.pitch_down = deg2rad(25);
lay(end+1, :) = {'front+rear 25 deg, body yaw +-20 deg', {f, r}, deg2rad(20), 1};
lay(end+1, :) = {'front+rear 25 deg, yaw +-20 deg, 10 s', {f, r}, deg2rad(20), 2};
lay(end+1, :) = {'front only, tilt 25 deg', {f}, 0, 1};
f2 = f; f2.xyz = [0.30 0 0.25]; f2.pitch_down = deg2rad(45);
lay(end+1, :) = {'one on top of the lidar tower, tilt 45 deg', {f2}, 0, 1};

res = 0.05;
[gx, gy] = meshgrid(-5:res:5);
d = hypot(gx, gy);
foot = [-0.40 0.43 -0.24 0.24];                     % footprint: feet and trunk, base frame
dx = max(max(foot(1) - gx, gx - foot(2)), 0);
dy = max(max(foot(3) - gy, gy - foot(4)), 0);
dfoot = hypot(dx, dy);
ring = d >= 0.5 & d <= 5;
near = dfoot >= 0.1 & dfoot <= 0.5;
n = size(lay, 1);
cov = zeros(n, 1); covNear = zeros(n, 1); pts = zeros(n, 1);
obsAll = false([size(gx), n]);
for k = 1:n
    obs = false(size(gx));
    nf = opts.Frames * lay{k, 4};
    for m = 1:numel(lay{k, 2})
        for fr = 0:nf - 1
            yaw = lay{k, 3} * sin(2 * pi * fr / opts.Frames);   % one sweep per 5 s
            RB = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
            [seg, box] = robotOccluders(qStand, pB, RB, RB * armB + pB);
            [pS, RS] = lidarPose(lay{k, 2}{m}, pB, RB);
            [P, np] = plantLidar(pS, RS, fr, E, seg, box, L);
            W = double(P) * RS' + pS';
            W = W(~selfHit(W, seg, box), :);
            gnd = abs(W(:, 3)) < 0.03;
            ix = round((W(gnd, 1) + 5) / res) + 1;
            iy = round((W(gnd, 2) + 5) / res) + 1;
            okc = ix >= 1 & iy >= 1 & ix <= size(gx, 2) & iy <= size(gx, 1);
            obs(sub2ind(size(gx), iy(okc), ix(okc))) = true;
            pts(k) = pts(k) + np;
        end
    end
    cov(k) = nnz(obs & ring) / nnz(ring);
    covNear(k) = nnz(obs & near) / nnz(near);
    obsAll(:, :, k) = obs;
end
T = table(lay(:, 1), round(100 * cov, 1), round(100 * covNear, 1), round(pts ./ (opts.Frames * [lay{:, 4}]')), ...
    'VariableNames', {'layout', 'SCN01_ring_0p5_5m_pct', 'SCN02_near_ring_pct', 'points_per_frame'});
disp(T);
if opts.Save
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    writetable(T, fullfile(root, 'docs', 'analysis', 'lidar_coverage.csv'));
    fig = figure('Visible', 'off', 'Position', [0 0 1200 800]);
    tl = tiledlayout(fig, 2, ceil(n / 2), 'TileSpacing', 'compact');
    for k = 1:n
        ax = nexttile(tl);
        imagesc(ax, -5:res:5, -5:res:5, obsAll(:, :, k) + 0.3 * ring + 0.3 * near);
        axis(ax, 'xy', 'equal', 'tight');
        title(ax, sprintf('%s\nring %.1f %%, near %.1f %%', lay{k, 1}, 100 * cov(k), 100 * covNear(k)), 'FontSize', 9);
        colormap(ax, gray);
    end
    title(tl, 'Observed 5 cm ground cells after a 5 s scan (white), robot standing at the origin facing +x');
    exportgraphics(fig, fullfile(root, 'docs', 'analysis', 'lidar_coverage.png'), 'Resolution', 110);
    close(fig);
end
end

function s = selfHit(W, seg, box)
% Points on the robot itself (they do not count as ground observations).
s = false(size(W, 1), 1);
o = (W - box.c(:)') * box.R;
s = s | all(abs(o) <= box.h(:)' + 0.02, 2);
for k = 1:size(seg, 1)
    a = seg(k, 1:3); b = seg(k, 4:6); ab = b - a;
    t = min(max((W - a) * ab' / max(ab * ab', 1e-12), 0), 1);
    s = s | vecnorm(W - (a + t * ab), 2, 2) <= seg(k, 7) + 0.02;
end
end