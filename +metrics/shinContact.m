function r = shinContact(run, env, opts)
%SHINCONTACT How far the shins go into the stairs, ground truth only.
%   r = metrics.shinContact(run, env): run from metrics.loadRun, env the true
%   stair geometry (envGeometry / plantRun(...).env). In the plant only the
%   foot spheres touch the stairs, so a shin can pass through them unnoticed.
%   The shin is the four collision boxes of the calf link in robot/b2z1.urdf
%   (a thin bar bowed up to 3.6 cm forward of the line knee to foot), without
%   the rotor at the knee. The depth of a point inside a stair brick is the
%   shorter way out, up or through the front face.
%   r.depth     deepest penetration per leg (1 x 4: FR FL RR RL), m
%   r.maxDepth  over all legs
%   r.share     share of the samples with a shin deeper than opts.Tol, per leg
%   r.time      time of the deepest penetration (NaN if none)
%   r.pass      maxDepth <= opts.Tol
arguments
    run (1,1) struct
    env (1,1) struct
    opts.Tol (1,1) double = 0.005       % m
    opts.Dt (1,1) double = 0.02         % s, sample spacing
    opts.After (1,1) double = 0         % s, ignore the start
end
g = run.gt; t = g.t(:);
step = max(1, round(opts.Dt / median(diff(t))));
ks = find(t >= opts.After); ks = ks(1:step:end);
S = shinPoints();
D = zeros(numel(ks), 4);
for a = 1:numel(ks)
    k = ks(a);
    R = quatToR(double(g.state.q_WB(k, :))');
    p = double(g.state.p_WB(k, :))';
    for leg = 1:4
        q = double(g.state.q(k, 3 * leg - 2:3 * leg))';
        L = legPoints(q, leg);
        pt = p + R * (L(:, 3) + rotX(q(1)) * rotY(q(2) + q(3)) * S);
        for b = 2:env.n_steps + 1
            lo = env.pos(b, :) - env.size(b, :) / 2; hi = env.pos(b, :) + env.size(b, :) / 2;
            in = pt(1, :) > lo(1) & pt(1, :) < hi(1) & pt(2, :) > lo(2) & pt(2, :) < hi(2) & pt(3, :) < hi(3);
            if any(in)
                D(a, leg) = max(D(a, leg), max(min(hi(3) - pt(3, in), pt(1, in) - lo(1))));
            end
        end
    end
end
r.depth = max(D, [], 1);
[r.maxDepth, i] = max(max(D, [], 2));
r.share = mean(D > opts.Tol, 1);
r.time = NaN;
if r.maxDepth > 0, r.time = t(ks(i)); end
r.pass = r.maxDepth <= opts.Tol;
end

function S = shinPoints()
% Points on the calf collision boxes, calf frame (z up the shin, foot at z = -0.35).
% Columns: box centre x, z, pitch, size x, y, z (tShinContact compares them with the URDF).
B = metrics.shinBoxes();
S = zeros(3, 0);
for b = 1:size(B, 1)
    [x, y, z] = ndgrid(linspace(-0.5, 0.5, 9) * B(b, 4), [-0.5 0.5] * B(b, 5), [-0.5 0.5] * B(b, 6));
    S = [S, [B(b, 1); 0; B(b, 2)] + rotY(B(b, 3)) * [x(:)'; y(:)'; z(:)']]; %#ok<AGROW>
end
end

function R = rotX(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rotY(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end
