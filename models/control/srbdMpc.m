function [f, fH, info, iA] = srbdMpc(x0, xref, contact, rF, iA0, M, hipC, own)
%SRBDMPC Single-rigid-body convex MPC (Di Carlo et al. 2018) for controller W.
%   x0       [12x1] measured SRBD state [rpy; p_W; omega_W; v_W] (p = CoM)
%   xref     [12xN] reference per step (BodyRefBus.x_ref, first M.n columns used)
%   contact  [4xN]  scheduled contact per step (GaitScheduleBus.contact_horizon)
%   rF       [3x4xN] foot positions relative to the CoM, W, per step
%   iA0      warm start (active set of the previous solve)
%   M        controlWParams().mpc
%   hipC     [3x4] hip joints relative to the CoM, body axes, own [4xN] feet that stand where they are
%            until then (optional: without them the leg length limit is off)
%   f   [3x4] ground reaction forces of the first step (W)
%   fH  [3x4xnb] the force plan per block of M.blk steps each; info.status (>0 ok), info.iter,
%   info.solve_time (s); iA active set for the next warm start [5 x 4 x nb, as a vector].
%   Dynamics linearised about the reference yaw (small roll and pitch), forward
%   Euler; decision variables are the forces of the feet that are down over a whole
%   block, condensed into one dense QP. The condensing uses the structure of the
%   dynamics instead of full matrix products; footForceQp solves the QP, the
%   general active-set solver only takes over if it does not settle.
%#codegen
t0 = tic;
n = M.n; nu = 12;
nb = numel(M.blk);
yaw = mean(xref(3, 1:n));
Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
IWinv = (Rz * M.I_B * Rz') \ eye(3);
At = Rz' * M.dt;
% The feet stay where they are when the body moves off its reference, so the torque of
% the foot forces changes: -(p - p_ref) x F, here with the total force F = [0 0 m g].
Ka = M.k_arm * M.m * M.g * M.dt * IWinv * [0 -1 0; 1 0 0; 0 0 0];
% move blocking: the forces are held over M.blk(j) steps in block j; on: foot-blocks that
% carry force, col: their columns in the QP (feet in the air have no variables)
ke = cumsum(M.blk(:)); ks0 = ke - M.blk(:) + 1;
on = false(4, nb); col = zeros(4, nb); nf = 0;
for j = 1:nb
    for i = 1:4
        on(i, j) = all(contact(i, ks0(j):ke(j)));
        if on(i, j), col(i, j) = 3 * nf; nf = nf + 1; end
    end
end
nv = 3 * nf;
f = zeros(3, 4); fH = zeros(3, 4, nb); iA = false(5 * 4 * nb, 1);
info.status = int32(1); info.iter = int32(0); info.solve_time = 0; info.leg = 0;
legOn = nargin > 7 && M.w_leg > 0;
if nf == 0, info.solve_time = toc(t0); return, end
NV = nu * nb; NR = 5 * 4 * nb;
% x: state without any foot force, S = dx_k/du, both carried from step to step
Smax = zeros(nu, NV); Hmax = zeros(NV, NV); gmax = zeros(NV, 1);
Xf = zeros(6, n); Sk = zeros(6, NV, n);       % free state and its slope [rpy; p] per step
q = M.Q(:); x = x0(:);
for k = 1:n
    jb = 1; while ke(jb) < k, jb = jb + 1; end
    nc = 0; for i = 1:4, if on(i, jb), nc = max(nc, col(i, jb) + 3); end, end
    for j = 1:jb, for i = 1:4, if on(i, j), nc = max(nc, col(i, j) + 3); end, end, end
    xp = x;
    x(1:3) = xp(1:3) + At * xp(7:9);
    x(4:6) = xp(4:6) + M.dt * xp(10:12);
    x(7:9) = xp(7:9) + Ka * (xp(4:6) - xref(4:6, k));
    x(12) = xp(12) - M.g * M.dt;
    for c = 1:nc
        s4 = Smax(4, c); s5 = Smax(5, c); s6 = Smax(6, c);
        w1 = Smax(7, c); w2 = Smax(8, c); w3 = Smax(9, c);
        for r = 1:3
            Smax(r, c) = Smax(r, c) + At(r, 1) * w1 + At(r, 2) * w2 + At(r, 3) * w3;
            Smax(3 + r, c) = Smax(3 + r, c) + M.dt * Smax(9 + r, c);
        end
        Smax(7, c) = w1 + Ka(1, 1) * s4 + Ka(1, 2) * s5 + Ka(1, 3) * s6;
        Smax(8, c) = w2 + Ka(2, 1) * s4 + Ka(2, 2) * s5 + Ka(2, 3) * s6;
        Smax(9, c) = w3 + Ka(3, 1) * s4 + Ka(3, 2) * s5 + Ka(3, 3) * s6;
    end
    for i = 1:4
        if on(i, jb)
            r = rF(:, i, k); c = col(i, jb);
            Smax(7:9, c + (1:3)) = Smax(7:9, c + (1:3)) + IWinv * [0 -r(3) r(2); r(3) 0 -r(1); -r(2) r(1) 0] * M.dt;
            for a = 1:3, Smax(9 + a, c + a) = Smax(9 + a, c + a) + M.dt / M.m; end
        end
    end
    if legOn
        Xf(:, k) = x(1:6);
        for c = 1:nc, for r = 1:6, Sk(r, c, k) = Smax(r, c); end, end
    end
    e = q .* (x - xref(:, k));
    for c = 1:nc
        v = zeros(nu, 1); h = 0;
        for r = 1:nu, v(r) = q(r) * Smax(r, c); h = h + Smax(r, c) * e(r); end
        gmax(c) = gmax(c) + h;
        for d = 1:c
            h = 0; for r = 1:nu, h = h + v(r) * Smax(r, d); end
            Hmax(d, c) = Hmax(d, c) + h;
        end
    end
end
% limits A u <= b per foot-block: fz <= fz_max, |fx|, |fy| <= mu fz (pyramid), minus the reserve
% for the corrections of later prediction errors (tube): none in the first block, where the
% state is measured, more toward the end of the horizon
Amax = zeros(NR, NV); bmax = zeros(NR, 1); map = zeros(NR, 1); nr = 0;
for j = 1:nb
    ns = sum(double(on(:, j))); mr = M.tube_t * M.tube_grow(j);
    for i = 1:4
        if on(i, j)
            % the force cost counts from an even share of the weight (M.f_ref)
            c = col(i, j); rw = M.R * M.blk(j);
            for a = 1:3, Hmax(c + a, c + a) = Hmax(c + a, c + a) + rw; end
            gmax(c + 3) = gmax(c + 3) - M.f_ref * rw * M.m * M.g / ns;
            Amax(nr + 1, c + 3) = 1; bmax(nr + 1) = M.fz_max - M.tube_z * M.tube_grow(j);
            Amax(nr + 2, c + 1) = 1;  Amax(nr + 3, c + 1) = -1;
            Amax(nr + 4, c + 2) = 1;  Amax(nr + 5, c + 2) = -1;
            for a = 2:5, Amax(nr + a, c + 3) = -M.mu; bmax(nr + a) = -mr; end
            for a = 1:5, map(nr + a) = 20 * (j - 1) + 5 * (i - 1) + a; end
            nr = nr + 5;
        end
    end
end
for c = 1:nv, for d = 1:c - 1, Hmax(c, d) = Hmax(d, c); end, end
assert(nv <= NV); assert(nr <= NR);
iAw = false(nr, 1); for r = 1:nr, iAw(r) = iA0(map(r)); end
opt = mpcActiveSetOptions; opt.MaxIterations = M.max_iter; opt.UseHessianAsInput = true;
W0 = false(5, nf); cap = zeros(nf, 1); mt = zeros(nf, 1);
for r = 1:nf
    for a = 1:5, W0(a, r) = iAw(5 * (r - 1) + a); end
    cap(r) = bmax(5 * (r - 1) + 1); mt(r) = -bmax(5 * (r - 1) + 2);
end
[U, ok, it, Wo] = footForceQp(Hmax(1:nv, 1:nv), gmax(1:nv), cap, mt, M.mu, W0, 15);
% Leg length: a standing foot stays where it is, so when the body moves away the knee
% runs into its stop, and no joint torque can prevent that late. Where the plan above
% makes a standing leg longer than M.leg_max, solve again with a penalty on the excess
% (soft: there is always a solution). Without such a leg nothing changes.
if ok && legOn
    U1 = U; H2 = Hmax; g2 = gmax; nh = 0;
    for k = 1:n
        jb = 1; while ke(jb) < k, jb = jb + 1; end
        xk = Xf(:, k);
        for c = 1:nv, for r = 1:6, xk(r) = xk(r) + Sk(r, c, k) * U1(c); end, end
        dy = xk(3) - yaw;
        Rk = Rz * [1 -dy xk(2); dy 1 -xk(1); -xk(2) xk(1) 1];      % small roll and pitch
        for i = 1:4
            if own(i, k) && on(i, jb)
                rh = Rk * hipC(:, i);
                d = rF(:, i, k) + xref(4:6, k) - xk(4:6) - rh;
                len = sqrt(d(1)^2 + d(2)^2 + d(3)^2);
                info.leg = max(info.leg, len);
                if len > M.leg_max
                    nd = d / len;
                    a = [-Rz' * cross(rh, nd); -nd];               % d len / d [rpy; p]
                    v = zeros(NV, 1); e0 = len - M.leg_max;
                    for c = 1:nv
                        for r = 1:6, v(c) = v(c) + a(r) * Sk(r, c, k); end
                        e0 = e0 - v(c) * U1(c);
                    end
                    for c = 1:nv
                        g2(c) = g2(c) + M.w_leg * e0 * v(c);
                        for r = 1:nv, H2(r, c) = H2(r, c) + M.w_leg * v(r) * v(c); end
                    end
                    nh = nh + 1;
                end
            end
        end
    end
    if nh > 0
        [U3, ok3, it3, Wo3] = footForceQp(H2(1:nv, 1:nv), g2(1:nv), cap, mt, M.mu, Wo, 15);
        if ok3, U = U3; Wo = Wo3; it = it + it3; end       % else the plan without the limit
    end
end
status = double(it); iAo = false(nr, 1);
if ok
    for r = 1:nf, for a = 1:5, iAo(5 * (r - 1) + a) = Wo(a, r); end, end
else
    [U2, st2, iA2] = mpcActiveSetSolver(Hmax(1:nv, 1:nv), gmax(1:nv), Amax(1:nr, 1:nv), bmax(1:nr), zeros(0, nv), zeros(0, 1), iAw, opt);
    U(1:nv) = U2(1:nv); status = double(st2); iAo(1:nr) = iA2(1:nr);
end
for j = 1:nb
    ns = max(sum(double(on(:, j))), 1);
    for i = 1:4
        if on(i, j)
            if status > 0
                for a = 1:3, fH(a, i, j) = U(col(i, j) + a); end
            else
                fH(3, i, j) = M.m * M.g / ns;
            end
        end
    end
end
if status > 0, for r = 1:nr, iA(map(r)) = iAo(r); end, end
f = fH(:, :, 1);
info.status = int32(status); info.iter = int32(max(status, 0)); info.solve_time = toc(t0);
end
