function [ee, info] = keepUpPlan(t, ball, est, K, B)
%KEEPUPPLAN Strike planner for the paddle keep-up (FUN-01, level L1).
%   ee (EeRefBus, task STRIKE): blade pose and velocity at the next hit.
%   ee.p / ee.q = TCP pose at the hit, ee.twist(1:3) = blade-centre velocity
%   at the hit (along the blade normal), ee.t_hit = hit time (0: no hit
%   planned, hold the home pose). Planning runs at 50 Hz and re-plans each
%   step from the latest ball estimate.
%   The ball is predicted (drag model) to where its centre comes down to
%   the plane B.r above the home blade height. The outgoing velocity sends
%   it K.apex above the blade and back over the home blade centre; the
%   blade normal is along (v_out - v_in) and its normal speed follows from
%   the restitution law v_out_n = -e (v_in_n - v_p_n) + v_p_n.
%   K: planningParams().keepup; B: params.ball. est: base pose (W).
%#codegen
RB = quatToR(est.q_WB);
yaw = atan2(RB(2, 1), RB(1, 1));
Ry = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
off = K.offset(:);
cHome = est.p_WB(:) + Ry * (K.tcp_home(:) + off);   % blade centre home (blade level)
cHome(3) = est.p_WB(3) + K.tcp_home(3);              % height relative to the base
ee = homeRef(t, est, Ry, K);
info = struct('t_hit', 0, 'p_hit', zeros(3, 1), 'v_in', zeros(3, 1), 'v_out', zeros(3, 1), 'n', [0; 0; 1], 'vpn', 0);
if ~ball.tracking
    return
end
% predict the ball down to the hit plane (descending)
zHit = cHome(3) + B.r;
p = ball.p(:); v = ball.v(:);
found = false; tk = 0; h = 0.01;
for k = 1:150
    [p1, v1] = ballFlight(p, v, h, B.kd);
    if v1(3) < 0 && p1(3) <= zHit && p(3) > zHit
        s = (p(3) - zHit) / (p(3) - p1(3));
        p = p + s * (p1 - p); v = v + s * (v1 - v);
        tk = tk + s * h;
        found = true;
        break
    end
    p = p1; v = v1; tk = tk + h;
end
if ~found || tk < K.t_min
    return
end
% outgoing velocity: apex K.apex above the hit, back over the home centre
vzo = sqrt(2 * 9.81 * K.apex);
Tf = 2 * vzo / 9.81;
dxy = cHome(1:2) - p(1:2);
vo = [K.k_xy * dxy / Tf; vzo];
n = vo - v; n = n / norm(n);
% limit the blade tilt
ct = cos(K.tilt_max);
if n(3) < ct
    nxy = n(1:2) / max(norm(n(1:2)), 1e-9);
    n = [sin(K.tilt_max) * nxy; ct];
end
vpn = n' * v + n' * (vo - v) / (1 + B.e);
vpn = min(max(vpn, 0), K.v_max);
c = p - B.r * n;                       % blade centre at the hit
% keep the hit point within reach of home
d = c - cHome;
dn = norm(d(1:2));
if dn > K.reach
    c(1:2) = cHome(1:2) + d(1:2) * K.reach / dn;
end
R = bladeR(n, Ry);
ee.task = EeTask.STRIKE;
ee.p = c - R * off;
ee.q = rToQuat(R);
ee.twist = [vpn * n; 0; 0; 0];
ee.t_hit = t + tk;
ee.w_task = ones(6, 1);
info.t_hit = ee.t_hit; info.p_hit = p; info.v_in = v; info.v_out = vo; info.n = n; info.vpn = vpn;
end

function ee = homeRef(t, est, Ry, K)
ee.t = t;
ee.valid = true;
ee.task = EeTask.STRIKE;
ee.p = est.p_WB(:) + Ry * K.tcp_home(:);
ee.q = rToQuat(Ry);
ee.twist = zeros(6, 1);
ee.acc = zeros(6, 1);
ee.w_task = ones(6, 1);
ee.t_hit = 0;
ee.wrench_ff = zeros(6, 1);
ee.residual = zeros(5, 1);
end

function R = bladeR(n, Ry)
% TCP frame with z = blade normal, x = base forward projected on the blade
x = Ry(:, 1) - (Ry(:, 1)' * n) * n;
x = x / norm(x);
R = [x, cross(n, x), n];
end

function q = rToQuat(R)
tr = trace(R);
if tr > 0
    s = 2 * sqrt(tr + 1);
    q = [0.25 * s; (R(3, 2) - R(2, 3)) / s; (R(1, 3) - R(3, 1)) / s; (R(2, 1) - R(1, 2)) / s];
elseif R(1, 1) > R(2, 2) && R(1, 1) > R(3, 3)
    s = 2 * sqrt(1 + R(1, 1) - R(2, 2) - R(3, 3));
    q = [(R(3, 2) - R(2, 3)) / s; 0.25 * s; (R(1, 2) + R(2, 1)) / s; (R(1, 3) + R(3, 1)) / s];
elseif R(2, 2) > R(3, 3)
    s = 2 * sqrt(1 + R(2, 2) - R(1, 1) - R(3, 3));
    q = [(R(1, 3) - R(3, 1)) / s; (R(1, 2) + R(2, 1)) / s; 0.25 * s; (R(2, 3) + R(3, 2)) / s];
else
    s = 2 * sqrt(1 + R(3, 3) - R(1, 1) - R(2, 2));
    q = [(R(2, 1) - R(1, 2)) / s; (R(1, 3) + R(3, 1)) / s; (R(2, 3) + R(3, 2)) / s; 0.25 * s];
end
q = q / norm(q);
end
