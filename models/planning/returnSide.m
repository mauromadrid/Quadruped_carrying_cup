function s = returnSide(s, t, ball, home, K, G, B)
%RETURNSIDE Side steps to a ball beyond the arm's reach and the body shift (FUN-03).
%   s = returnSide(s, t, ball, home, K, G, B): s.goal is where the base shall be beside its
%   place home (m along y of the table's play frame, left +), s.on whether it steps.
%   The ball's line is taken as in returnLean. If it lies past the band the standing robot
%   covers (reach plus K.lean_max), the base steps over until the arm reaches it (less
%   K.step_lean), at most K.step_max, and only if the time to the hit is enough for that
%   (stepMove, plus K.step_t0): a late step would hit the ball on two feet. A choice is kept for its ball, K.step_hold
%   after the hit the robot goes back to its place.
%#codegen
[Rf, f0] = playFrame(G);
b.p = Rf' * (ball.p(:) - f0); b.v = Rf' * ball.v(:);
h = Rf(1:2, 1:2)' * (reshape(home(1:2), 2, 1) - f0(1:2));
if s.t_hit > 0 && t > s.t_hit + K.step_hold                    % done with this ball
    s.goal = 0; s.t_hit = 0;
end
if s.t_hit > 0 || ~ball.tracking || b.v(1) > -0.5 || any(ball.P_diag(1:2) > K.sig_step^2) || b.p(1) < h(1) + K.x(2), return, end
dx = h(1) + K.x(1) - b.p(1);
y = b.p(2) + b.v(2) / b.v(1) * dx - h(2);
over = min(y - K.reach_y(1, 1), 0) + max(y - K.reach_y(1, 2), 0);
if abs(over) < K.lean_max + 0.02 || abs(over) > K.step_max + K.step_lean + K.step_far, return, end
d = sign(over) * min(abs(over) - K.step_lean, K.step_max);
left = timeTo(b.p, b.v, h(1) + K.x(1), G, B);
if left < K.step_t0 + 2 * sqrt(abs(d) / K.step_a(1)), return, end
s.goal = d; s.t_hit = t + left;
end

function T = timeTo(p, v, x, G, B)
% Time until the ball gets to x, through its bounce on the table (which slows it by a quarter).
h = 0.01; T = 0;
for k = 1:200
    [p1, v1] = ballFlight(p, v, h, B.kd);
    if v1(3) < 0 && p1(3) < G.z + B.r && p1(1) > G.x0 && p1(1) < G.x0 + G.len
        p1(3) = G.z + B.r; v1 = [G.e_t * v1(1:2); -G.e * v1(3)];
    end
    T = T + h;
    if p1(1) <= x, return, end
    p = p1; v = v1;
end
end
