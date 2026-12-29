function [v, w] = paddleBounce(v, w, n, vb, B)
%PADDLEBOUNCE Ball velocity and spin after a hit on the paddle's rubber.
%   [v, w] = paddleBounce(v, w, n, vb, B): n unit normal toward the ball, vb velocity of
%   the blade at the contact, B params.ball. With B.net_on > 0 the change of the speed
%   along the slip and the normal and of the spin across them comes from a small network
%   (B.net) trained on 622 measured hits on a smooth allround rubber (tt_rackets,
%   Gossard et al. 2026; docs/design/table-tennis-spin.md); the measured rubber takes the
%   spin about the normal away. Outside the measured speeds it goes over to
%   ballBounceSpin with the values fitted to the same hits. net_on 0: ballBounceSpin with
%   the assumed B.e, B.mu, B.grip.
%#codegen
if B.net_on < 1
    [v, w] = ballBounceSpin(v, w, n, vb, B.e, B.mu, B.grip, B.r);
    return
end
N = B.net;
vr = v - vb; vn = n' * vr;
if vn >= 0, return, end
[v0, w0] = ballBounceSpin(v, w, n, vb, max(N.e(1) + N.e(2) * abs(vn), 0.5), N.mu_fit, N.grip_fit, B.r);
s = vr - vn * n - B.r * cross(w, n);            % slip of the contact point
if norm(s) < 1e-6, v = v0; w = w0; return, end
x = s / norm(s); y = cross(n, x);
u = [x' * vr; vn; B.r * y' * w * 2 / 3];        % spin over 1.5 / r, as in the training
d = max(max(N.lo - u, u - N.hi) ./ N.soft, 0);  % how far outside the measured hits
g = max(1 - max(d), 0);
a = tanh(N.W1 * ((min(max(u, N.lo), N.hi) - N.mu) ./ N.sd) + N.b1);
a = tanh(N.W2 * a + N.b2);
c = N.W3 * a + N.b3;
v1 = v + c(1) * x + c(2) * n;
w1 = w + 1.5 / B.r * c(3) * y - (n' * w) * n;
v = g * v1 + (1 - g) * v0;
w = g * w1 + (1 - g) * w0;
end
