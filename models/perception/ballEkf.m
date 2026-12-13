function [s, ball] = ballEkf(s, t, det, est, P)
%BALLEKF Ball EKF (contracts 5.2, BallStateBus): state [p; v] in W with the
%   drag flight model (ballFlight), updated with stereo detections at their
%   capture time det.t, output predicted to t (latency compensated).
%   s: filter state (ballEkfInit); det: BallDetectionBus; est: RobotStateBus
%   (base pose, taken as the pose at capture: the base moves little in 45 ms
%   while standing); P: perceptionParams (P.stereo, P.ball, P.ball_ekf).
%   A detection outside the 4-sigma gate means the ball was hit (or a wrong
%   track): the filter restarts from it, the velocity from the last two
%   detections, and counts a bounce when the ball turned upward.
%#codegen
E = P.ball_ekf;
if det.detected && det.t > s.t_meas + 1e-6
    [pS, RS] = stereoPose(P.stereo);
    RB = quatToR(est.q_WB);
    z = est.p_WB(:) + RB * (pS + RS * det.p_cam(:));
    sig = P.stereo.ball_sigma0 + P.stereo.ball_sigma_r * norm(det.p_cam)^2;
    Rm = (sig^2 + E.sigma_extra^2) * eye(3);
    restart = true;
    if s.n_meas >= 2
        dt = det.t - s.t_x;
        [pp, vp, F] = ballFlight(s.x(1:3), s.x(4:6), dt, P.ball.kd);
        G = [0.5 * dt^2 * eye(3); dt * eye(3)];
        Pp = F * s.P * F' + G * (E.q_acc^2 * eye(3)) * G';
        y = z - pp;
        Sy = Pp(1:3, 1:3) + Rm;
        if y' * (Sy \ y) < E.gate^2 || s.n_meas < 4
            K = Pp(:, 1:3) / Sy;
            s.x = [pp; vp] + K * y;
            s.P = (eye(6) - K * [eye(3), zeros(3)]) * Pp;
            s.P = 0.5 * (s.P + s.P');
            s.t_x = det.t;
            s.n_meas = s.n_meas + 1;
            restart = false;
        end
    end
    if restart
        if s.n_meas >= 4
            % established track left the gate: the ball was hit. Restart
            % from this detection; the next one gives the new velocity.
            if s.x(6) < 0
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
end
ball = P.tpl.ball;
ball.t = t;
ball.valid = s.n_meas >= 3 && t - s.t_meas < E.timeout;
ball.p = zeros(3, 1); ball.v = zeros(3, 1); ball.P_diag = zeros(6, 1);
if s.n_meas >= 1
    [ball.p, ball.v, F] = ballFlight(s.x(1:3), s.x(4:6), t - s.t_x, P.ball.kd);
    ball.P_diag = diag(F * s.P * F');
end
ball.tracking = ball.valid;
ball.n_bounces = int32(s.n_bounces);
end
