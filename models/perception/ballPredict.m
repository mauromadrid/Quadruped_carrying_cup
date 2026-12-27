function [x, P, hit] = ballPredict(x, P, T, t0, pad, Pp)
%BALLPREDICT Ball EKF prediction over T seconds from time t0, with the
%   paddle impact (the robot knows its own paddle: a known input, not a
%   random jump). Steps of at most 5 ms: drag flight (ballFlight) with
%   continuous white-acceleration noise of density E.q_acc. In a step where
%   the ball centre crosses the plane B.r above the blade, inside the disc,
%   moving toward it, the flight stops at the crossing, the impact law of
%   the plant (contracts 5.3) is applied, v+ = vb + Jv (v- - vb) with
%   Jv = e_t (I - n n') - e n n' (relative normal velocity reversed and
%   scaled by e, tangential scaled by e_t), and the flight continues. The
%   covariance goes through the saltation matrix of the impact,
%     Xi = blkdiag(I, Jv) + ([v+; a+] - blkdiag(I, Jv) [v-; a-]) [n' 0] / vn-,
%   (the hit time moves with the state: vn- is the relative normal velocity
%   before the hit), plus Q_hit for the restitution, blade normal, blade
%   velocity and blade position errors.
%   pad: paddle buffer (ballEkf s.pad, rows [t; c; n; v; w; on]), the blade
%   pose taken from the newest sample at or before each step, moved with its
%   velocity. hit: 1 when an impact was applied.
%   Pp: perceptionParams (P.ball, P.paddle, P.ball_ekf).
%#codegen
E = Pp.ball_ekf;
B = Pp.ball;
hit = 0;
n = max(1, ceil(abs(T) / 0.005));
h = T / n;
qc = E.q_acc^2;
tau = t0;
for k = 1:n
    p = x(1:3); v = x(4:6);
    [p1, v1, F] = ballFlight(p, v, h, B.kd);
    impact = false;
    if h > 0
        [on, c, nb, vp, w] = paddleAt(pad, tau);
        if on
            h0 = nb' * (p - c) - B.r;
            h1 = nb' * (p1 - (c + vp * h)) - B.r;
            if h0 >= 0 && h1 < 0
                % refine the crossing on the flight arc (two secant steps)
                s = h0 / (h0 - h1);
                for it = 1:2
                    [ps, ~] = ballFlight(p, v, s * h, B.kd);
                    hs = nb' * (ps - (c + vp * s * h)) - B.r;
                    s = min(max(s + hs / (h0 - h1), 0), 1);
                end
                [pc, vc, F1] = ballFlight(p, v, s * h, B.kd);
                cc = c + vp * s * h;
                d = pc - cc; d = d - (nb' * d) * nb;
                vb = vp + cross(w, d);
                vn = nb' * (vc - vb);
                if norm(d) < Pp.paddle.radius && vn < 0
                    impact = true;
                    Nn = nb * nb';
                    Jv = B.e_t * (eye(3) - Nn) - B.e * Nn;
                    vt = (vc - vb) - vn * nb;
                    vplus = vb + Jv * (vc - vb);
                    am = [0; 0; -9.81] - B.kd * norm(vc) * vc;
                    ap = [0; 0; -9.81] - B.kd * norm(vplus) * vplus;
                    Xi = blkdiag(eye(3), Jv) + ([vplus; ap] - [vc; Jv * am]) * [nb', zeros(1, 3)] / vn;
                    Qv = (E.sig_e * vn)^2 * Nn + (E.sig_et^2 * (vt' * vt)) * (eye(3) - Nn) ...
                        + ((1 + B.e) * vn * E.sig_tilt)^2 * (eye(3) - Nn) + E.sig_vpad^2 * eye(3);
                    Qp = E.sig_ppad^2 * Nn;
                    [p1, v1, F2] = ballFlight(pc, vplus, (1 - s) * h, B.kd);
                    P = F1 * P * F1' + qn(qc, s * h);
                    P = Xi * P * Xi' + blkdiag(Qp, Qv);
                    P = F2 * P * F2' + qn(qc, (1 - s) * h);
                    hit = 1;
                end
            end
        end
    end
    if ~impact
        P = F * P * F' + qn(qc, abs(h));
    end
    x = [p1; v1];
    tau = tau + h;
end
P = 0.5 * (P + P');
end

function Q = qn(qc, h)
% continuous white acceleration of density qc over h
Q = qc * [h^3 / 3 * eye(3), h^2 / 2 * eye(3); h^2 / 2 * eye(3), h * eye(3)];
end

function [on, c, nb, vp, w] = paddleAt(pad, tau)
% newest buffered blade state at or before tau, moved to tau with its velocity
on = false; c = zeros(3, 1); nb = [0; 0; 1]; vp = zeros(3, 1); w = zeros(3, 1);
j = 0;
for i = size(pad, 2):-1:1
    if pad(1, i) > 0 && pad(1, i) <= tau + 1e-9
        j = i;
        break
    end
end
if j == 0
    for i = 1:size(pad, 2)          % older than the buffer: oldest sample
        if pad(1, i) > 0
            j = i;
            break
        end
    end
end
if j > 0 && pad(14, j) > 0.5
    on = true;
    dt = tau - pad(1, j);
    vp = pad(8:10, j); w = pad(11:13, j);
    c = pad(2:4, j) + vp * dt;
    nb = pad(5:7, j) + cross(w, pad(5:7, j)) * dt;
    nb = nb / norm(nb);
end
end
