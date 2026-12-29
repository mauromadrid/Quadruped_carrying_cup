function [v, w] = ballBounceSpin(v, w, n, vb, e, mu, grip, r)
%BALLBOUNCESPIN Ball velocity and spin after a bounce on a moving surface.
%   n: unit normal toward the ball, vb: surface velocity at the contact, e: normal
%   restitution. The contact point slips over the surface with
%   vT = tangential part of (v - vb) + w x (-r n). The friction impulse opposes it and
%   changes the tangential velocity by -a vT, a = min(mu (1 + e) |vn| / |vT|, grip):
%   sliding with friction mu, or the contact grips. grip = 0.4: a thin shell
%   (inertia 2/3 m r^2) rolls off; above 0.4 an elastic rubber throws the spin back.
%   The same impulse turns the ball. After Nonomura et al. (table) and its use for rubber.
%#codegen
vr = v - vb;
vn = n' * vr;
if vn >= 0, return, end
vT = vr - vn * n - r * cross(w, n);
s = norm(vT);
a = min(mu * (1 + e) * abs(vn) / max(s, 1e-9), grip);
dv = -a * vT;
v = v + dv - (1 + e) * vn * n;
w = w + 1.5 / r * cross(dv, n);          % torque arm -r n, inertia 2/3 m r^2
end
