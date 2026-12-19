function [f, info, iA] = forceQp(wDes, fMpc, rF, stance, JtR, iA0, Q, fzCap, fPrev)
%FORCEQP Whole-body force QP of controller W (one TS_CTRL step).
%   min  |A f - wDes|^2_W + w_mpc |f - fMpc|^2 + w_reg |f|^2
%   s.t. friction pyramid and 0 <= fz <= fz_max on stance feet, f = 0 on
%        swing feet, |tau_leg| <= tau_margin * tau_max with tau_leg = -JtR_i f_i
%   wDes  [6x1] desired body wrench about the CoM [F; tau] (W, gravity included)
%   fMpc  [3x4] MPC forces; rF [3x4] feet relative to the CoM (W)
%   stance [4x1] logical; JtR [3x3x4] per leg J_i' R' (joint torque per W force)
%   fzCap [4x1] (optional) largest vertical force per foot (N), below Q.fz_max
%   fPrev [3x4] (optional) forces of the last step, with the weight Q.w_df
%   f [3x4]; info.status, info.solve_time; iA warm start.
%#codegen
t0 = tic;
if nargin < 8, fzCap = Q.fz_max * ones(4, 1); end
A = zeros(6, 12);
for i = 1:4
    r = rF(:, i);
    A(:, 3 * i - 2:3 * i) = [eye(3); 0 -r(3) r(2); r(3) 0 -r(1); -r(2) r(1) 0];
end
Wd = Q.w_wrench(:);
H = A' * (Wd .* A) + (Q.w_mpc + Q.w_reg) * eye(12);
if nargin > 8, H = H + Q.w_df * eye(12); end
H = (H + H') / 2;
g = -A' * (Wd .* wDes(:)) - Q.w_mpc * fMpc(:);
if nargin > 8, g = g - Q.w_df * fPrev(:); end
% 6 cone rows + 6 torque rows per leg
nc = 12 * 4;
Ac = zeros(nc, 12); b = zeros(nc, 1);
row = 0;
for i = 1:4
    c = 3 * i - 2;
    s = double(stance(i));
    Ac(row + 1, c + 2) = 1;
    Ac(row + 2, c + 2) = -1; b(row + 2) = -fzCap(i) * s;
    Ac(row + 3, [c c + 2]) = [-1 Q.mu];
    Ac(row + 4, [c c + 2]) = [1 Q.mu];
    Ac(row + 5, [c + 1 c + 2]) = [-1 Q.mu];
    Ac(row + 6, [c + 1 c + 2]) = [1 Q.mu];
    Jl = JtR(:, :, i);
    tm = Q.tau_margin * Q.tau_max(:);
    Ac(row + 7:row + 9, c:c + 2) = Jl;   b(row + 7:row + 9) = -tm;   %  J f >= -tm  (tau = -J f <= tm)
    Ac(row + 10:row + 12, c:c + 2) = -Jl; b(row + 10:row + 12) = -tm; % -J f >= -tm (tau >= -tm)
    row = row + 12;
end
opt = mpcActiveSetOptions;
opt.MaxIterations = Q.max_iter;
opt.UseHessianAsInput = true;
[x, status, iA] = mpcActiveSetSolver(H, g, -Ac, -b, zeros(0, 12), zeros(0, 1), iA0, opt);
if status <= 0
    fS = fMpc .* repmat(double(stance(:)'), 3, 1);
    for i = 1:4                              % keep the cap, along the same direction
        if fS(3, i) > fzCap(i), fS(:, i) = fS(:, i) * (fzCap(i) / fS(3, i)); end
    end
    x = fS(:);
    iA = false(nc, 1);
end
f = reshape(x, 3, 4);
info.status = int32(status);
info.solve_time = toc(t0);
end
