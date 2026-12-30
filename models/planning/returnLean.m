function lean = returnLean(lean, ball, p_ref, K, G)
%RETURNLEAN Sideways body shift that brings a ball into the arm's reach (FUN-03).
%   lean = returnLean(lean, ball, p_ref, K, G), along y of the table's play frame: the ball
%   flies in a vertical plane (drag and the bounce keep it there), so its line meets the
%   plane x = base + K.x(1) at a known y long before the hit. From one place the arm returns
%   lines in a band beside the base: K.reach_y(1, :) for slow balls and the narrower
%   K.reach_y(2, :) for fast ones, which leave the swing less time (speed along the table
%   before the bounce: K.reach_v). Outside it the body shifts by the excess, at most
%   K.lean_max (the feet stay where they are). Without a ball coming, or for one out of
%   reach even so (K.lean_far past the shifted band): 0. Full lean and a swing after an
%   unreachable ball once tipped the robot over its left feet (EKF, seed 2).
%#codegen
[Rf, f0] = playFrame(G);
ball.p = Rf' * (ball.p(:) - f0); ball.v = Rf' * ball.v(:);
p_ref = Rf(1:2, 1:2)' * (reshape(p_ref(1:2), 2, 1) - f0(1:2));
if ~ball.tracking || ball.v(1) > -0.5
    lean = 0;
    return
end
if any(ball.P_diag(1:2) > K.sig_p^2) || ball.p(1) < p_ref(1) + K.x(2), return, end   % rough estimate, or at the hit: as it was
y = ball.p(2) + ball.v(2) / ball.v(1) * (p_ref(1) + K.x(1) - ball.p(1)) - p_ref(2);
vx = -ball.v(1);
if ball.v(3) > 0 && ball.p(1) < G.x0 + 0.5 * G.len, vx = vx / G.e_t; end    % already bounced: as before the bounce
a = min(max((vx - K.reach_v(1)) / (K.reach_v(2) - K.reach_v(1)), 0), 1);
band = (1 - a) * K.reach_y(1, :) + a * K.reach_y(2, :);
over = min(y - band(1), 0) + max(y - band(2), 0);
lean = min(max(over, -K.lean_max), K.lean_max);
if abs(over) > K.lean_max + K.lean_far, lean = 0; end
end
