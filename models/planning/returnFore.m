function s = returnFore(s, ball, p_ref, K, G)
%RETURNFORE Body shift toward the table for slow balls, away from it for fast ones (table tennis).
%   s = returnFore(s, ball, p_ref, K, G): the robot stands so far from the table that
%   fast balls leave the arm enough time. Slow balls drop too low on the way there, but
%   leave time to shift the body: K.fore_max toward the table for a ball slower than
%   K.fore_v(1) (speed along the table before the bounce), nothing above K.fore_v(2).
%   Balls above K.back_v(1) that bounce near the net arrive 1 m high, out of reach: the
%   body shifts back, by K.back_max from K.back_v(2) on (lower there, and more time).
%   Chosen once per ball, as soon as its estimate is good (K.sig_step), and kept until
%   the ball is gone. s.goal: the shift (m, along x of the play frame), s.on: chosen.
%#codegen
[Rf, f0] = playFrame(G);
v = Rf(:, 1)' * ball.v(:); x = Rf(:, 1)' * (ball.p(:) - f0);
xr = Rf(1:2, 1)' * (reshape(p_ref(1:2), 2, 1) - f0(1:2));
if ~ball.tracking || v > -0.5
    s.goal = 0; s.on = false;
    return
end
if s.on || any(ball.P_diag(1:2) > K.sig_step^2) || x < xr + K.x(2), return, end
v = -v;
if ball.v(3) > 0 && x < G.x0 + 0.5 * G.len, v = v / G.e_t; end    % already bounced: as before the bounce
s.goal = K.fore_max * min(max((K.fore_v(2) - v) / (K.fore_v(2) - K.fore_v(1)), 0), 1) ...
    - K.back_max * min(max((v - K.back_v(1)) / (K.back_v(2) - K.back_v(1)), 0), 1);
s.on = true;
end
