function [x, ev] = plantBall(x, dt, pad, B, zFloor, G)
%PLANTBALL One step of the analytic ball model (contracts 5.3): flight with
%   quadratic drag, paddle impact, floor.
%   x   = [p(3); v(3); live] ball state, W (live 0: no ball in play).
%   pad = struct c (blade centre, W), n (blade normal, W), v (blade centre
%         velocity, W), w (blade angular velocity, W), radius.
%   B   = params.ball. ev: 0 none, 1 paddle hit, 2 ball on the floor (out),
%         3 table bounce, 4 net.
%   G   = table (optional): params.table with z (height of its top, W) and on.
%         Bounce: normal velocity reversed and scaled by G.e, tangential scaled
%         by G.e_t. Net: the ball loses its speed across it and drops.
%   The blade is a disc of zero thickness; a hit happens when the ball
%   centre crosses the plane B.r above it, inside the disc, moving toward it.
%   Impact: relative normal velocity reversed and scaled by B.e, relative
%   tangential velocity scaled by B.e_t. The paddle is not pushed back (a
%   2.7 g ball against a welded paddle on a 6 kg arm).
%#codegen
ev = 0;
if x(7) < 0.5
    return
end
p = x(1:3); v = x(4:6);
h0 = pad.n' * (p - pad.c) - B.r;          % height above the blade surface
% flight: semi-implicit Euler (2 ms steps, ball under 10 m/s)
a = [0; 0; -9.81] - B.kd * norm(v) * v;
v1 = v + a * dt;
p1 = p + v1 * dt;
% blade moves too: compare with its pose at the end of the step
c1 = pad.c + pad.v * dt;
h1 = pad.n' * (p1 - c1) - B.r;
if h0 >= 0 && h1 < 0
    s = h0 / (h0 - h1);                   % crossing fraction of the step
    pc = p + s * (p1 - p);
    cc = pad.c + s * pad.v * dt;
    d = pc - cc; d = d - (pad.n' * d) * pad.n;
    if norm(d) < pad.radius   % radius 0: no paddle
        vb = pad.v + cross(pad.w, d);    % blade velocity at the contact
        vr = v1 - vb;
        vn = pad.n' * vr;
        if vn < 0
            vt = vr - vn * pad.n;
            v1 = vb + B.e_t * vt - B.e * vn * pad.n;
            p1 = cc + d + (B.r + 1e-4) * pad.n + v1 * (1 - s) * dt;
            ev = 1;
        end
    end
end
if nargin > 5 && G.on
    zt = G.z + B.r;
    if p(3) >= zt && p1(3) < zt && v1(3) < 0          % table top
        s = (p(3) - zt) / (p(3) - p1(3));
        pc = p + s * (p1 - p);
        if pc(1) > G.x0 && pc(1) < G.x0 + G.len && abs(pc(2) - G.y0) < G.width / 2
            v1 = [G.e_t * v1(1:2); -G.e * v1(3)];
            p1 = [pc(1:2); zt] + v1 * (1 - s) * dt;
            ev = 3;
        end
    end
    xn = G.x0 + G.len / 2;
    if (p(1) - xn) * (p1(1) - xn) < 0 && p1(3) < G.z + G.net + B.r && p1(3) > G.z && abs(p1(2) - G.y0) < G.width / 2
        p1(1) = p(1);
        v1 = [-0.1 * v1(1); 0.3 * v1(2); 0.3 * v1(3)];
        ev = 4;
    end
end
if p1(3) < zFloor + B.r
    p1(3) = zFloor + B.r;
    v1 = zeros(3, 1);
    x(7) = 0;
    ev = 2;
end
x(1:3) = p1; x(4:6) = v1;
end
