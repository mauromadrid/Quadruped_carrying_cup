function [w, s] = spinNet(s, tc, z, seen, fresh, G, N)
%SPINNET Spin of a flying ball from the last 45 camera points, by a small network.
%   [w, s] = spinNet(s, tc, z, seen, fresh, G, N): tc capture time of the frame, z the
%   measured ball centre (W), seen: the ball was detected in it, fresh: a new flight
%   starts (forget the old points). G: table with z (height of its top, W) and frame.
%   N: weights (perceptionParams P.spin_net), trained on 200000 simulated paths with the
%   noise of the stereo camera and with drag, Magnus force, friction and restitution
%   varied from path to path (tools/tennis/spinnet.py). w: spin (rad/s, W) before the
%   bounce on the table (column 1) and after it (column 2); zero until s.n >= N.n_min
%   points are in.
%   From N.x_min past the near edge on the estimate is held: the network has not seen
%   points so close, and the spin does not change any more before the paddle.
%   s: buf [x; y; z; seen] newest last, t0 time of the first point, n points seen.
%#codegen
if fresh, s.buf(:) = 0; s.n = 0; s.t0 = tc; s.near = false; s.w(:) = 0; end
w = zeros(3, 2);
if s.n == 0 && ~seen, return, end
if s.n == 0, s.t0 = tc; end
[Rf, f0] = playFrame(G);
s.buf(:, 1:end - 1) = s.buf(:, 2:end);
s.buf(:, end) = 0;
if seen
    p = Rf' * (z(:) - f0) - [G.x0; G.y0; G.z - 0.76];
    s.near = p(1) < N.x_min;
    s.buf(:, end) = [(p - [0.9; 0; 1.0]) .* [1; 1.5; 3]; 1];
    s.n = s.n + 1;
end
if s.n < N.n_min, return, end
if s.near, w = s.w; return, end
x = [reshape(s.buf(1:3, :), [], 1); s.buf(4, :)'; tc - s.t0];
w = Rf * reshape(spinNetEval(x, N), 3, 2);
s.w = w;
end
