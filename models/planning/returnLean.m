function lean = returnLean(lean, ball, p_ref, K)
%RETURNLEAN Sideways body shift for a ball to the side of the arm's reach (FUN-03).
%   lean = returnLean(lean, ball, p_ref, K): the ball flies in a vertical plane
%   (drag and the bounce keep it there), so its line meets the plane x = base +
%   K.x(1) at a known y long before the hit. Lines within K.reach_y (m, beside the
%   base reference p_ref) need no lean; past it the body shifts by the excess, at
%   most K.lean_max (the feet stay where they are). Without a ball coming, or for one
%   out of reach even so (K.lean_far past the leant reach): 0. Full lean and a swing
%   after an unreachable ball once tipped the robot over its left feet (EKF, seed 2).
%#codegen
if ~ball.tracking || ball.v(1) > -0.5
    lean = 0;
    return
end
if any(ball.P_diag(1:2) > K.sig_p^2) || ball.p(1) < p_ref(1) + K.x(2), return, end   % rough estimate, or at the hit: as it was
y = ball.p(2) + ball.v(2) / ball.v(1) * (p_ref(1) + K.x(1) - ball.p(1)) - p_ref(2);
over = min(y - K.reach_y(1), 0) + max(y - K.reach_y(2), 0);
lean = min(max(over, -K.lean_max), K.lean_max);
if abs(over) > K.lean_max + K.lean_far, lean = 0; end
end
