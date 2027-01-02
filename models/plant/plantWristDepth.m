function [wd, pS, RS] = plantWristDepth(g, lat, P, rn, pad)
%PLANTWRISTDEPTH Wrist depth image (WristDepthBus) of the floor, the pedestal, the cup and the paddle on its stand.
%   Pinhole camera on the hand (P.wrist: pose in the TCP frame, fields of
%   view), optical frame z along TCP x, x = -TCP y, y = -TCP z. Each pixel is
%   the depth (along optical z) of the nearest of: the floor z = 0, the
%   pedestal box (top P.ped(3), footprint P.pedestal.size, yaw P.ped(4)) and
%   the cup (upright cylinder, radius P.cup.outer_radius, on the pedestal;
%   not drawn once latched, it is then in the hand). Depth noise sigma0 +
%   sigma_r * depth, from rn (standard normal, same size); 0 = no return
%   (beyond r_max or nearer than r_min). The paddle: a flat
%   blade (disc) and a handle (box) on a column at P.pad_stand, not drawn once
%   taken (pad). Stairs and the robot itself are not
%   drawn (the camera looks sideways and down at the pedestal).
%#codegen
if nargin < 5, pad = false; end
H = size(P.wd0.depth, 1); W = size(P.wd0.depth, 2);
wd = P.wd0;
s = g.state;
Rg = quatToR(s.q_tcp);
pS = s.p_tcp + Rg * P.wrist.xyz(:);
RS = Rg * [0 0 1; -1 0 0; 0 -1 0];         % columns: optical x = -TCP y, y = -TCP z, z = TCP x (in W)
fx = (W / 2) / tan(P.wrist.hfov / 2);
fy = (H / 2) / tan(P.wrist.vfov / 2);
cp = [P.ped(1); P.ped(2)];
cy = cos(P.ped(4)); sy = sin(P.ped(4));
hx = P.pedestal.size(1) / 2; hy = P.pedestal.size(2) / 2;
top = P.ped(3);
zc0 = top; zc1 = top + P.cup.height;
rc = P.cup.outer_radius;
drawCup = ~lat;
hp = P.pad_stand(1:2)'; zp = P.pad_stand(3); cp2 = cos(P.pad_stand(4)); sp2 = sin(P.pad_stand(4));
bl = hp + P.paddle.offset(1) * [cp2; sp2]; hh = P.paddle.handle(:) / 2; ws = P.paddle.stand_size(1) / 2;
D = zeros(H, W, 'single');
for v = 1:H
    for u = 1:W
        dC = [(u - 0.5 - W / 2) / fx; (v - 0.5 - H / 2) / fy; 1];   % optical frame, z = 1
        d = RS * dC;                       % W, length = depth scale
        best = inf;
        % floor
        if d(3) < -1e-6
            tt = -pS(3) / d(3);
            if tt > 0, best = tt; end
        end
        % pedestal: box from z = 0 to top, rotated footprint
        o = pS(1:2) - cp;
        ol = [cy * o(1) + sy * o(2); -sy * o(1) + cy * o(2)];
        dl = [cy * d(1) + sy * d(2); -sy * d(1) + cy * d(2)];
        tt = slab([ol; pS(3)], [dl; d(3)], [-hx; -hy; 0], [hx; hy; top]);
        if tt < best, best = tt; end
        % cup: vertical cylinder side and its top rim disc (open top: the water)
        if drawCup
            e = pS(1:2) - cp;
            A = d(1)^2 + d(2)^2;
            B = 2 * (e(1) * d(1) + e(2) * d(2));
            C = e(1)^2 + e(2)^2 - rc^2;
            disc = B^2 - 4 * A * C;
            if A > 1e-12 && disc >= 0
                tt = (-B - sqrt(disc)) / (2 * A);
                z = pS(3) + tt * d(3);
                if tt > 0 && z >= zc0 && z <= zc1 && tt < best, best = tt; end
            end
            if abs(d(3)) > 1e-9
                tt = (zc1 - pS(3)) / d(3);
                q = pS(1:2) + tt * d(1:2) - cp;
                if tt > 0 && q' * q <= rc^2 && tt < best, best = tt; end
            end
        end
        % the paddle's stand, and the paddle on it
        o = pS(1:2) - hp;
        ol = [cp2 * o(1) + sp2 * o(2); -sp2 * o(1) + cp2 * o(2)];
        dl = [cp2 * d(1) + sp2 * d(2); -sp2 * d(1) + cp2 * d(2)];
        tt = slab([ol; pS(3)], [dl; d(3)], [-ws; -ws; 0], [ws; ws; zp - P.paddle.stand_size(2)]);
        if tt < best, best = tt; end
        if ~pad
            tt = slab([ol; pS(3)], [dl; d(3)], [-hh(1); -hh(2); zp - hh(3)], [hh(1); hh(2); zp + hh(3)]);
            if tt < best, best = tt; end
            if abs(d(3)) > 1e-9
                tt = (zp - pS(3)) / d(3);
                q = pS(1:2) + tt * d(1:2) - bl;
                if tt > 0 && q' * q <= P.paddle.radius^2 && tt < best, best = tt; end
            end
        end
        if best < inf && best >= P.wrist.r_min && best <= P.wrist.r_max
            D(v, u) = single(best + (P.wrist.sigma0 + P.wrist.sigma_r * best) * rn(v, u));
        end
    end
end
wd.depth = D;
end

function t = slab(o, d, lo, hi)
% Entry distance of the ray o + t d into the box [lo, hi] (inf: missed).
t0 = 0; t1 = inf;
for k = 1:3
    if abs(d(k)) < 1e-12
        if o(k) < lo(k) || o(k) > hi(k), t = inf; return, end
    else
        a = (lo(k) - o(k)) / d(k); b = (hi(k) - o(k)) / d(k);
        if a > b, c = a; a = b; b = c; end
        t0 = max(t0, a); t1 = min(t1, b);
        if t0 > t1, t = inf; return, end
    end
end
t = t0;
if t <= 0, t = inf; end
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end