function G = envGeometry(env, nMax, riserDh, treadDd)
%ENVGEOMETRY Contact bricks of an environment, in W.
%   G = envGeometry('S17', nMax) returns nMax + 1 bricks: the floor slab
%   (top at z = 0) and nMax stair bricks. Stair brick k spans from the k-th
%   riser to the end of the top landing, with its top at the k-th step
%   height, so a foot on any tread touches exactly one brick top. Bricks not
%   used by the environment are parked 50 m below the floor. 'ROUGH' lays the
%   bricks as low boards across the path instead (params.env.board_*).
%   riserDh, treadDd: per-step perturbations (ScenarioBus.riser_dh,
%   tread_dd), default zero.
%   G.size [n x 3], G.pos [n x 3] (brick centres), G.top [n x 1],
%   G.x0/x1/y0/y1 footprint, G.n_steps.
arguments
    env (1,:) char
    nMax (1,1) double {mustBeInteger, mustBePositive} = 6
    riserDh (:,1) double = zeros(10, 1)
    treadDd (:,1) double = zeros(10, 1)
end
p = defaultParams();
e = find(strcmp(p.env.names, env));
assert(~isempty(e), 'Unknown env %s', env);
nR = p.env.n_risers(e);
assert(nR <= nMax, 'Env %s has %d risers, the plant was built for %d', env, nR, nMax);

n = nMax + 1;
G.size = repmat([0.1 0.1 0.1], n, 1);
G.pos = repmat([0 0 -50], n, 1);
G.top = -inf(n, 1);
G.size(1, :) = p.env.floor_size;
G.pos(1, :) = [0 0 -p.env.floor_size(3) / 2];
G.top(1) = 0;

riser = p.env.riser(e) + riserDh(1:nR)';
tread = p.env.tread(e) + treadDd(1:nR)';
xr = p.env.x_first + [0, cumsum(tread(1:end - 1))];    % riser k front face
xEnd = p.env.x_first + sum(tread(1:end - 1)) + p.env.landing;
h = cumsum(riser);
for k = 1:nR
    L = xEnd - xr(k);
    G.size(k + 1, :) = [L, p.env.width, h(k)];
    G.pos(k + 1, :) = [xr(k) + L / 2, 0, h(k) / 2];
    G.top(k + 1) = h(k);
end
if strcmp(env, 'ROUGH')
    for k = 1:min(numel(p.env.board_x), nMax)
        hB = max(p.env.board_h(k) + riserDh(k), 0.005); L = p.env.board_l + treadDd(k);
        w = p.env.width / 2; yB = p.env.board_side(k) * w / 2;        % half of the path, or all of it
        if p.env.board_side(k) == 0, w = p.env.width; end
        G.size(k + 1, :) = [L, w, hB];
        G.pos(k + 1, :) = [p.env.board_x(k) + L / 2, yB, hB / 2];
        G.top(k + 1) = hB;
    end
end
G.x0 = G.pos(:, 1) - G.size(:, 1) / 2;
G.x1 = G.pos(:, 1) + G.size(:, 1) / 2;
G.y0 = G.pos(:, 2) - G.size(:, 2) / 2;
G.y1 = G.pos(:, 2) + G.size(:, 2) / 2;
G.n_steps = nR;
end
