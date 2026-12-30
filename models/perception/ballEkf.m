function [s, ball, d] = ballEkf(s, t, det, est, P)
%BALLEKF Ball EKF (contracts 5.2, BallStateBus): state [p; v] in W with the
%   drag flight model and the paddle impact (ballPredict), updated with
%   stereo detections at their capture time det.t, output predicted to t
%   (latency compensated).
%   s: filter state (ballEkfInit); det: BallDetectionBus; est: RobotStateBus
%   (base pose, buffered in s.base and taken at the detection's capture
%   time: the base sways while the arm strikes; TCP pose and twist give the blade, buffered in s.pad so
%   that a hit inside the camera latency is predicted from the blade state
%   at that time); P: perceptionParams (P.stereo, P.ball, P.paddle,
%   P.ball_ekf). With P.ball_ekf.impact false the paddle is ignored and a
%   hit shows only as a gate violation. With P.ball_ekf.ut true the prediction
%   is unscented (ballPredictUT, the UKF of the comparison).
%   A detection outside the gate means an unmodelled hit (or a wrong track):
%   the filter restarts from it, the velocity from the next detection. The points for
%   the spin (spinNet) are kept if it is still the same flight. A ball that was flying
%   away from the robot never is: the next one starts close to where it was.
%   n_bounces counts the hits (modelled or restarts with the ball falling).
%   d (diagnostics, for the replay tools): d.nis of this step's detection
%   (NaN without one), d.event (0 none, 1 update, 2 restart after a hit,
%   3 start or re-start), d.P the full covariance at t, d.hit 1 when the
%   update's prediction applied an impact.
%#codegen
E = P.ball_ekf;
if P.ball_ekf.fit.on && s.fit.ok, P.ball_ekf.q_spin = P.ball_ekf.q_spin_fit; P.ball_ekf.sig_vspin = P.ball_ekf.sig_vspin_fit; end
d = struct('nis', NaN, 'event', 0, 'P', zeros(6), 'hit', 0);
% blade state from the estimate (newest last)
s.pad(:, 1:end - 1) = s.pad(:, 2:end);
s.pad(:, end) = paddleState(t, est, P);
s.base(:, 1:end - 1) = s.base(:, 2:end);
s.base(:, end) = [t; est.p_WB(:); est.q_WB(:)];
pad = s.pad;
if ~E.impact
    pad(14, :) = 0;
end
tc0 = s.t_meas; fresh = false; zs = zeros(3, 1);
if det.detected && det.t > s.t_meas + 1e-6
    [pS, RS] = stereoPose(P.stereo);
    b = baseAt(s.base, det.t);                    % base pose at the capture time
    z = b(1:3) + quatToR(b(4:7)) * (pS + RS * det.p_cam(:));
    sig = P.stereo.ball_sigma0 + P.stereo.ball_sigma_r * norm(det.p_cam)^2;
    Rm = (sig^2 + E.sigma_extra^2) * eye(3);
    restart = true;
    if s.n_meas >= 2
        [xp, Pp, hit] = predict(s.x, s.P, det.t - s.t_x, s.t_x, pad, P, s.w(:, 1 + s.tab));
        up = s.x(6) < 0 && xp(6) > 0 && hit < 1;      % bounced on the table
        y = z - xp(1:3);
        Sy = Pp(1:3, 1:3) + Rm;
        d.nis = y' * (Sy \ y);
        if d.nis < E.gate || s.n_meas < 4
            K = Pp(:, 1:3) / Sy;
            s.x = xp + K * y;
            if up, s.tab = true; end
            if hit > 0, fresh = true; end
            IKH = eye(6) - K * [eye(3), zeros(3)];
            s.P = IKH * Pp * IKH' + K * Rm * K';      % Joseph form
            s.P = 0.5 * (s.P + s.P');
            s.t_x = det.t;
            s.n_meas = s.n_meas + 1;
            restart = false;
            d.event = 1;
            if hit > 0
                s.n_bounces = s.n_bounces + 1;
                s.t_hit = det.t;
                d.hit = 1;
            end
        end
    end
    if restart
        d.event = 3;
        far = det.t - s.t_meas >= 0.05 || norm(z - s.z_last) > 0.4;       % another ball, not the next point of this one
        [Rf, ~] = playFrame(P.table);
        away = s.n_meas >= 2 && Rf(:, 1)' * s.x(4:6) > 0;
        if far || away || s.n_meas < 1, fresh = true; s.tab = false; end
        if ~fresh && s.n_meas >= 4 && s.x(6) < 0 && z(3) < P.table.z + 0.25, s.tab = true; end     % it left the prediction at its bounce
        if s.n_meas >= 4
            % established track left the gate: an unmodelled hit. Restart
            % from this detection; the next one gives the new velocity.
            d.event = 2;
            if s.x(6) < 0 && det.t - s.t_hit > 0.1
                s.n_bounces = s.n_bounces + 1;
            end
            s.x = [z; s.x(4:6)];
            s.P = blkdiag(Rm, 25 * eye(3));
            s.n_meas = 1;
        elseif s.n_meas >= 1 && det.t - s.t_meas < 0.05
            v0 = (z - s.z_last) / (det.t - s.t_meas);
            s.x = [z; v0];
            s.P = blkdiag(Rm, 2 * Rm / (det.t - s.t_meas)^2 + 0.1 * eye(3));
            s.n_meas = 2;
        else
            s.x = [z; zeros(3, 1)];
            s.P = blkdiag(Rm, 25 * eye(3));
            s.n_meas = 1;
        end
        s.t_x = det.t;
    end
    s.z_last = z;
    s.t_meas = det.t;
    zs = z;
end
if E.spin && det.t > 0 && (s.t_meas > tc0 || s.spin.n > 0)
    if fresh, s.w(:) = 0; s.tab = false; end
    [w, s.spin] = spinNet(s.spin, det.t, zs, s.t_meas > tc0, fresh, P.table, P.spin_net);
    if E.fit.on && ~E.fit.net, w(:) = 0; end
    if E.fit.on && s.t_meas > tc0
        [w, s.fit] = spinFit(s.fit, det.t, zs, P.stereo.ball_sigma0 + P.stereo.ball_sigma_r * norm(det.p_cam)^2, w, fresh, P.table, P.ball, E.fit);
        s.wf = w;
    elseif E.fit.on
        w = s.wf;
    end
    if s.spin.n >= P.spin_net.n_min, s.w = w; end
end
ball = P.tpl.ball;
ball.t = t;
ball.valid = s.n_meas >= 3 && t - s.t_meas < E.timeout;
ball.p = zeros(3, 1); ball.v = zeros(3, 1); ball.P_diag = zeros(6, 1); ball.w = zeros(3, 1);
if s.n_meas >= 1
    [xt, Pt] = predict(s.x, s.P, t - s.t_x, s.t_x, pad, P, s.w(:, 1 + s.tab));
    ball.w = s.w(:, 1 + (s.tab || (s.x(6) < 0 && xt(6) > 0)));
    ball.p = xt(1:3); ball.v = xt(4:6);
    d.P = Pt;
    ball.P_diag = diag(Pt);
end
ball.tracking = ball.valid;
ball.n_bounces = int32(s.n_bounces);
end

function [x, Pc, hit] = predict(x, Pc, T, t0, pad, P, w)
if P.ball_ekf.ut
    [x, Pc, hit] = ballPredictUT(x, Pc, T, t0, pad, P);     % UKF comparison
elseif P.ball_ekf.spin
    [x, Pc, hit] = ballPredict(x, Pc, T, t0, pad, P, w);
else
    [x, Pc, hit] = ballPredict(x, Pc, T, t0, pad, P);
end
end

function b = baseAt(buf, tc)
% newest buffered base pose [p; q] at or before tc (the oldest if none)
j = 0;
for i = size(buf, 2):-1:1
    if buf(1, i) > 0 && buf(1, i) <= tc + 1e-9
        j = i;
        break
    end
end
if j == 0
    j = size(buf, 2);
    for i = 1:size(buf, 2)
        if buf(1, i) > 0
            j = i;
            break
        end
    end
end
b = buf(2:8, j);
end

function b = paddleState(t, est, P)
% [t; blade centre; blade normal; blade-centre velocity; angular velocity; on], W
Rg = quatToR(est.q_tcp);
r = Rg * P.paddle.offset(:);
w = est.twist_tcp(4:6);
on = double(est.held_object == ObjectId.PADDLE);
b = [t; est.p_tcp(:) + r; Rg(:, 3); est.twist_tcp(1:3) + cross(w, r); w; on];
end
