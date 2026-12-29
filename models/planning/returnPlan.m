function [ee, s] = returnPlan(s, t, ball, est, zone, K, B, G, aim)
%RETURNPLAN Strike planner for returning launched balls (FUN-02 to FUN-04).
%   The ball is predicted through its bounce on the table (G: params.table with
%   z, height of the top, W). Along the part behind the near edge, hit points
%   K.dx apart are tried with the return times K.T and hand angles K.ph
%   (strikeSolve); the one with the smallest cost is taken. The swing starts
%   K.T_sw before the hit; from K.t_fix before the hit the choice is kept and
%   only the ball's update moves it, unless that hit asks too much of the arm:
%   then hits at least K.t_re ahead compete with it (an early choice from a rough
%   estimate was once kept to the end, 25 cm beside the ball). From then on the
%   cost is that of the swing from where the arm is, in the time left: priced from
%   the ready pose, a jump of 12 cm at 0.3 s asked for 6 rad/s and missed.
%   ee (task STRIKE): TCP pose and blade twist at the hit, ee.t_hit (0: none,
%   the arm waits at K.q_ready); ee.w_task(4:6) = 0: the hand may turn on the
%   way, the arm task swings in joint space (armTask, swingRef).
%   zone: 0 middle of the far half, 1 left, 2 right (seen by the robot).
%       3: at aim = [m behind the near table edge; m left of the centre line], moved
%       onto the far half, K.aim_in inside its edges and K.aim_net behind the net.
%   s: returnPlanInit().
%   K.spin: the ball's spin (ball.w) bends its path, changes its bounce and the blade.
%   G.frame: the plan is made in the table's play frame (playFrame), ee is in W.
%#codegen
if nargin < 9, aim = [K.land * G.len; 0]; end
[Rf, f0] = playFrame(G);
ball.p = Rf' * (ball.p(:) - f0); ball.v = Rf' * ball.v(:); ball.w = Rf' * ball.w(:);
[ee, s] = planInFrame(s, t, ball, Rf' * (est.p_WB(:) - f0), Rf' * quatToR(est.q_WB), est, zone, K, B, G, aim(:));
RE = Rf * quatToR(ee.q);
ee.p = f0 + Rf * ee.p; ee.q = rotToQuatP(RE);
ee.twist = [Rf * ee.twist(1:3); Rf * ee.twist(4:6)];
end

function [ee, s] = planInFrame(s, t, ball, pB, RB, est, zone, K, B, G, aim)
% pB, RB: base pose; ball, ee and s in the play frame
[pR, RR] = armFk(K.q_ready, K.tcp);
ee = readyRef(t, pB + RB * pR, RB * RR);
if ~ball.tracking || ball.v(1) > -0.5 || any(ball.P_diag(1:3) > K.sig_p^2)
    if t > s.t_hit, s.on = false; end
    return
end
if t > s.t_hit, s.on = false; end
tgt = [G.x0 + K.land * G.len; G.y0; G.z + B.r];
if zone == 1, tgt(2) = G.y0 + G.width / 4; elseif zone == 2, tgt(2) = G.y0 - G.width / 4;
elseif zone == 3
    tgt(1) = G.x0 + min(max(aim(1), G.len / 2 + K.aim_net), G.len - K.aim_in);
    tgt(2) = G.y0 + min(max(aim(2), K.aim_in - G.width / 2), G.width / 2 - K.aim_in);
end
fixed = s.on && s.t_hit - t < K.t_fix;
kept = fixed;
h = 0.01;
best = s.r; best.cost = inf;
bx = 0; bT = 0; bph = 0; bt = 0;
qs = est.q(13:18); vs = est.qd(13:18);
for pass = 1:2                             % 2: the choice kept asks too much, others may replace it
    p = ball.p(:); v = ball.v(:); w = ball.w(:) * K.spin; tk = 0;
    if v(3) < 0 && p(3) < G.z + B.r && p(3) > G.z - 0.04 && p(1) > G.x0 && p(1) < G.x0 + G.len
        p(3) = G.z + B.r + 1e-4;           % at the bounce the estimate can lie just inside the table
    end
    xl = inf;                                  % base-frame x of the last point tried
    for k = 1:150
        [p1, v1] = ballFlightSpin(p, v, w, h, B);
        if v1(3) < 0 && p1(3) < G.z + B.r && p(3) >= G.z + B.r && p1(1) > G.x0 && p1(1) < G.x0 + G.len && abs(p1(2) - G.y0) < G.width / 2
            f = (p(3) - G.z - B.r) / (p(3) - p1(3));
            [pb, vb] = ballFlightSpin(p, v, w, f * h, B);
            if K.spin > 0
                [vb, w] = ballBounceSpin(vb, w, [0; 0; 1], zeros(3, 1), G.e, G.mu, G.grip, B.r);
            else
                vb = [G.e_t * vb(1:2); -G.e * vb(3)];
            end
            [p1, v1] = ballFlightSpin(pb, vb, w, (1 - f) * h, B);
        end
        if fixed
            if p(1) > s.xh && p1(1) <= s.xh
                f = (p(1) - s.xh) / (p(1) - p1(1));
                best = strikeSolve(p + f * (p1 - p), v + f * (v1 - v), tgt, s.T, s.ph, s.r.q, pB, RB, K, B, qs, vs, max(tk + f * h, 0.05), w);
                bx = s.xh; bT = s.T; bph = s.ph; bt = tk + f * h;
                break
            end
        elseif p1(1) < G.x0 - K.edge && tk > K.t_min + K.t_re * (pass - 1)
            pb = RB' * (p1 - pB);
            if pb(1) < K.x(1), break; end
            if pb(1) < K.x(2) && pb(1) < xl - K.dx
                xl = pb(1);
                for i = 1:numel(K.T)
                    for j = 1:numel(K.ph)
                        if pass == 1
                            r = strikeSolve(p1, v1, tgt, K.T(i), K.ph(j), K.q_ready, pB, RB, K, B, K.q_ready, zeros(6, 1), K.T_sw, w);
                        else
                            r = strikeSolve(p1, v1, tgt, K.T(i), K.ph(j), K.q_ready, pB, RB, K, B, qs, vs, tk + h, w);
                        end
                        if s.on && (abs(p1(1) - s.xh) > K.dx || K.ph(j) ~= s.ph), r.cost = r.cost + K.c_switch; end
                        if r.cost < best.cost
                            best = r; bx = p1(1); bT = K.T(i); bph = K.ph(j); bt = tk + h;
                        end
                    end
                end
            end
        end
        p = p1; v = v1; tk = tk + h;
    end
    if ~fixed || best.cost < K.c_max || s.t_hit - t < K.t_re, break; end
    fixed = false; kept = true;
end
late = kept && s.t_hit - t < K.t_re;
if best.cost < K.c_max || (kept && best.cost < K.c_drop) || (late && isfinite(best.cost))   % once swinging, the best there is
    s.on = true;
    s.r = best; s.xh = bx; s.T = bT; s.ph = bph; s.t_hit = t + bt;
elseif ~s.on
    return
elseif kept && ~late                       % no hit the arm can still make: let the ball go
    s.on = false;
    return
end
if s.t_hit - t > K.T_sw + 0.011, return, end    % the swing starts K.T_sw before the hit, as strikeSolve assumed
ee.p = s.r.p; ee.q = rotToQuatP(s.r.R); ee.twist = s.r.twist;
ee.t_hit = s.t_hit;
end

function ee = readyRef(t, p, R)
ee.t = t;
ee.valid = true;
ee.task = EeTask.STRIKE;
ee.p = p;
ee.q = rotToQuatP(R);
ee.twist = zeros(6, 1);
ee.acc = zeros(6, 1);
ee.w_task = [ones(3, 1); zeros(3, 1)];
ee.t_hit = 0;
ee.wrench_ff = zeros(6, 1);
ee.residual = zeros(5, 1);
end

function q = rotToQuatP(R)
q = [1 + R(1, 1) + R(2, 2) + R(3, 3); R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)];
if q(1) < 0.1                              % near a half turn: from the largest diagonal
    if R(1, 1) >= R(2, 2) && R(1, 1) >= R(3, 3)
        q = [R(3, 2) - R(2, 3); 1 + R(1, 1) - R(2, 2) - R(3, 3); R(1, 2) + R(2, 1); R(1, 3) + R(3, 1)];
    elseif R(2, 2) >= R(3, 3)
        q = [R(1, 3) - R(3, 1); R(1, 2) + R(2, 1); 1 + R(2, 2) - R(1, 1) - R(3, 3); R(2, 3) + R(3, 2)];
    else
        q = [R(2, 1) - R(1, 2); R(1, 3) + R(3, 1); R(2, 3) + R(3, 2); 1 + R(3, 3) - R(1, 1) - R(2, 2)];
    end
end
q = q / norm(q);
end
