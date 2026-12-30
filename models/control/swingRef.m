function [s, q, v, a] = swingRef(s, t, dt, ee, est, qa, A)
%SWINGREF Joint-space swing to a planned hit (table tennis returns).
%   Every step a quintic per joint from the current reference (angle, speed,
%   acceleration) to the joint state of the hit is evaluated one step ahead,
%   so a hit that moves with the ball's estimate changes the swing smoothly.
%   The hit: ee.p, ee.q = TCP pose, ee.twist = blade-centre velocity and hand
%   rotation at ee.t_hit (strikeSolve); its joint angles from the same inverse
%   kinematics and start posture as the planner. The plan is kept from
%   A.swing.t_latch before the hit; a moving body (shift, step) is carried on at its
%   speed for at most A.swing.t_body, and its speed is taken off the blade's; one first seen less than A.swing.t_min
%   ahead is not taken. Without a hit the arm goes to A.swing.q_ready.
%   s: armTaskInit().sw.
%#codegen
W = A.swing;
if ~s.init
    s.q = qa; s.v = zeros(6, 1); s.a = zeros(6, 1);
    s.t_hit = -1; s.t_ret = t + A.t_deploy;
    s.init = true;
end
swinging = s.t_hit > t + dt;
left = ee.t_hit - t;
if (swinging && left > W.t_latch) || left > W.t_min
    if ~swinging || norm(ee.p(:) - s.p) > 1e-9 || ee.t_hit ~= s.t_hit || norm(est.v_WB) > 0.05   % the plan is new or has moved, or the body moves
        RB = quatToR(est.q_WB);
        pD = RB' * (ee.p(:) - est.p_WB(:) - est.v_WB(:) * min(left, W.t_body));   % from where the body will be at the hit
        RD = RB' * quatToR(ee.q);
        qh = W.q_ready;
        for k = 1:W.ik_iter
            qh = armIkStep(qh, pD, RD, zeros(3, 1), zeros(3, 1), A.tcp, 1);
            qh = min(max(qh, A.q_min), A.q_max);
        end
        [~, ~, J] = armFk(qh, A.tcp + A.offset);
        vh = (J' * J + 1e-6 * eye(6)) \ (J' * [RB' * (ee.twist(1:3) - est.v_WB(:)); RB' * ee.twist(4:6)]);
        if all(isfinite(qh)) && all(isfinite(vh)) && max(abs(vh)) < 3.5
            f = 1;                           % a late change: only as far as the joints' speed and torque allow,
            if swinging                      % the speed of the hit first (it decides where the ball lands), then its place
                q1 = s.qh; v1 = s.vh; f = 0; ok = false;
                M = armMass(qh, A.pay_mass, A.pay_com) + diag(A.rotor);
                g = armGravity(qh, RB' * [0; 0; -9.81], A.pay_mass, A.pay_com);
                [m0, u0] = peakLoad(s, q1, v1, left, M, g, W);          % of the swing as it is: never a reason to refuse
                for i = 0:4
                    [m, u] = peakLoad(s, q1 + (1 - i / 4) * (qh - q1), vh, left, M, g, W);
                    if m <= W.v_lim && u <= max(W.u_lim, u0), f = 1 - i / 4; ok = true; break, end
                end
                if ok
                    qh = q1 + f * (qh - q1); f = 1;
                else                         % not even the speed alone: both in part
                    for i = 1:4
                        [m, u] = peakLoad(s, q1 + (1 - i / 4) * (qh - q1), v1 + (1 - i / 4) * (vh - v1), left, M, g, W);
                        if m <= max(W.v_lim, m0) && u <= max(W.u_lim, u0), f = 1 - i / 4; break, end
                    end
                    qh = q1 + f * (qh - q1); vh = v1 + f * (vh - v1);
                end
            end
            s.qh = qh; s.vh = vh; s.p = ee.p(:);
            if f > 0, s.t_hit = ee.t_hit; end
            s.t_ret = s.t_hit + W.t_back;
        end
    end
end
if s.t_hit > t + dt
    T = s.t_hit - t; qf = s.qh; vf = s.vh;
else
    T = s.t_ret - t; qf = W.q_ready; vf = zeros(6, 1);
end
if T > 2 * dt
    for i = 1:6
        [s.q(i), s.v(i), s.a(i)] = quinticTo(s.q(i), s.v(i), s.a(i), qf(i), vf(i), T, dt);
    end
elseif s.t_hit > t + dt                  % last step before the hit: straight on
    s.q = s.q + s.v * dt; s.a = zeros(6, 1);
else
    s.q = s.q + 0.05 * (qf - s.q); s.v = zeros(6, 1); s.a = zeros(6, 1);
end
q = min(max(s.q, A.q_min), A.q_max);
v = s.v; a = s.a;
end

function [m, u] = peakLoad(s, qf, vf, T, M, g, W)
% Largest joint speed (rad/s) and motor load (share of the torque limit; inertia M and
% gravity g at the hit) on the way from the current reference to (qf, vf) in T.
m = 0; u = 0;
for k = 1:7
    v = zeros(6, 1); a = zeros(6, 1);
    for i = 1:6, [~, v(i), a(i)] = quinticTo(s.q(i), s.v(i), s.a(i), qf(i), vf(i), T, k / 8 * T); end
    m = max(m, max(abs(v)));
    u = max(u, max(abs(M * a + g + W.b_visc .* v) ./ W.tau_max));
end
end

function [p, v, a] = quinticTo(p0, v0, a0, pf, vf, T, h)
% Quintic from (p0, v0, a0) at 0 to (pf, vf, 0) at T, evaluated at h.
c3 = (20 * (pf - p0) - (8 * vf + 12 * v0) * T - 3 * a0 * T^2) / (2 * T^3);
c4 = (30 * (p0 - pf) + (14 * vf + 16 * v0) * T + 3 * a0 * T^2) / (2 * T^4);
c5 = (12 * (pf - p0) - 6 * (vf + v0) * T - a0 * T^2) / (2 * T^5);
p = p0 + v0 * h + 0.5 * a0 * h^2 + c3 * h^3 + c4 * h^4 + c5 * h^5;
v = v0 + a0 * h + 3 * c3 * h^2 + 4 * c4 * h^3 + 5 * c5 * h^4;
a = a0 + 6 * c3 * h + 12 * c4 * h^2 + 20 * c5 * h^3;
end
