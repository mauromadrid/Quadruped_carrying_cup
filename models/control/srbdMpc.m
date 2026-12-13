function [f, fH, info, iA] = srbdMpc(x0, xref, contact, rF, iA0, M)
%SRBDMPC Single-rigid-body convex MPC (Di Carlo et al. 2018) for controller W.
%   x0       [12x1] measured SRBD state [rpy; p_W; omega_W; v_W] (p = CoM)
%   xref     [12xN] reference per step (BodyRefBus.x_ref, first M.n columns used)
%   contact  [4xN]  scheduled contact per step (GaitScheduleBus.contact_horizon)
%   rF       [3x4xN] foot positions relative to the CoM, W, per step
%   iA0      warm start (active set of the previous solve)
%   M        controlWParams().mpc
%   f   [3x4] ground reaction forces of the first step (W)
%   fH  [3x4xnb] the force plan per block of M.blk steps; info.status (>0 ok), info.iter,
%   info.solve_time (s); iA active set for the next warm start.
%   Dynamics linearised about the reference yaw (small roll and pitch),
%   discretised with forward Euler; decision variables are the 12 foot forces
%   of every step, condensed into one dense QP solved by an active-set method.
%#codegen
t0 = tic;
n = M.n;
nx = 12; nu = 12;
yaw = mean(xref(3, 1:n));
Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
IW = Rz * M.I_B * Rz';
IWinv = IW \ eye(3);
A = eye(nx);
A(1:3, 7:9) = Rz' * M.dt;
A(4:6, 10:12) = eye(3) * M.dt;
d = zeros(nx, 1); d(12) = -M.g * M.dt;

% condensed prediction X = Sx x0 + Su U + Sd, X = [x_1; ...; x_n]
Sx = zeros(nx * n, nx);
Su = zeros(nx * n, nu * n);
Sd = zeros(nx * n, 1);
Ak = eye(nx);
for k = 1:n
    Ak = A * Ak;
    Sx((k - 1) * nx + (1:nx), :) = Ak;
end
Bk = zeros(nx, nu);
for j = 1:n
    Bk(:) = 0;
    for i = 1:4
        r = rF(:, i, j);
        Bk(7:9, 3 * i - 2:3 * i) = IWinv * [0 -r(3) r(2); r(3) 0 -r(1); -r(2) r(1) 0] * M.dt;
        Bk(10:12, 3 * i - 2:3 * i) = eye(3) * (M.dt / M.m);
    end
    % x_k gets A^(k-1-j) (B_j u_j + d) for k > j
    P = eye(nx);
    for k = j:n
        rows = (k - 1) * nx + (1:nx);
        Su(rows, (j - 1) * nu + (1:nu)) = P * Bk;
        Sd(rows) = Sd(rows) + P * d;
        P = A * P;
    end
end
% move blocking: the forces are held over M.blk steps (nb = n / blk blocks);
% halves the QP and the active-set iterations
nb = n / M.blk;
Sb = zeros(nx * n, nu * nb);
for j = 1:nb
    for k = (j - 1) * M.blk + (1:M.blk)
        Sb(:, (j - 1) * nu + (1:nu)) = Sb(:, (j - 1) * nu + (1:nu)) + Su(:, (k - 1) * nu + (1:nu));
    end
end
Xref = reshape(xref(:, 1:n), [], 1);
L = repmat(M.Q(:), n, 1);
% which foot-blocks carry force: in contact over the whole block
on = false(nu * nb, 1);
for j = 1:nb
    ks = (j - 1) * M.blk + (1:M.blk);
    for i = 1:4
        on((j - 1) * nu + 3 * i - 2:(j - 1) * nu + 3 * i) = all(contact(i, ks));
    end
end
% swinging feet: a stiff penalty holds their forces at ~0 instead of
% constraints; with constraints the active-set solver spent up to 250 ms
% re-activating them after every liftoff and touchdown
rw = M.R * M.blk * ones(nu * nb, 1);
rw(~on) = M.R_swing;
H = Sb' * (L .* Sb) + diag(rw);
H = (H + H') / 2;
g = Sb' * (L .* (Sx * x0 + Sd - Xref));

% inequalities Ac U >= b per stance foot and block: fz <= fz_max,
% |fx| <= mu fz, |fy| <= mu fz (pyramid, gives fz >= 0); rows of swinging
% feet are left empty (0 >= -1, never active)
nc = 5 * 4 * nb;
Ac = zeros(nc, nu * nb); b = -ones(nc, 1);
row = 0;
for j = 1:nb
    for i = 1:4
        c = (j - 1) * nu + 3 * i - 2;    % fx index
        if on(c)
            Ac(row + 1, c + 2) = -1; b(row + 1) = -M.fz_max;
            Ac(row + 2, [c c + 2]) = [-1 M.mu]; b(row + 2) = 0;       % mu fz - fx >= 0
            Ac(row + 3, [c c + 2]) = [1 M.mu];  b(row + 3) = 0;       % mu fz + fx >= 0
            Ac(row + 4, [c + 1 c + 2]) = [-1 M.mu]; b(row + 4) = 0;
            Ac(row + 5, [c + 1 c + 2]) = [1 M.mu];  b(row + 5) = 0;
        end
        row = row + 5;
    end
end
iAw = iA0;
for r = 1:nc
    if b(r) == -1 && ~any(Ac(r, :))
        iAw(r) = false;
    end
end
opt = mpcActiveSetOptions;
opt.MaxIterations = M.max_iter;
opt.UseHessianAsInput = true;
[U, status, iA] = mpcActiveSetSolver(H, g, -Ac, -b, zeros(0, nu * nb), zeros(0, 1), iAw, opt);
U(~on) = 0;
if status <= 0
    % no solution in time: weight carried equally by the stance feet
    U = zeros(nu * nb, 1);
    for j = 1:nb
        ks = (j - 1) * M.blk + (1:M.blk);
        cj = all(contact(:, ks), 2);
        ns = max(sum(double(cj)), 1);
        for i = 1:4
            U((j - 1) * nu + 3 * i) = M.m * M.g / ns * double(cj(i));
        end
    end
    iA = false(nc, 1);
end
fH = reshape(U, 3, 4, nb);
f = fH(:, :, 1);
info.status = int32(status);
info.iter = int32(max(status, 0));     % exit flag > 0 is the iteration count
info.solve_time = toc(t0);
end
