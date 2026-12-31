function R = rlLegsParams()
%RLLEGSPARAMS Parameters of the learned leg controller (rlLegs, rlCup).
%   Weights from models/rl/stairPolicy.mat (1: forward, up) and stairPolicyDown.mat (2: backward, down).
%   dt, kp, kd, qs, gx, gy and the 0.25 rad action scale belong to the training
%   (b2z1-rl/env.py): change them only together with a new policy.
p = planningParams();
R = struct('t0', 0.3, 'dt', 0.02, 'v', [0.4 0.4], 'v_end', 0.15, 'k_end', 1, 't_blend', 0.3, 't_cup', 3, 'd_back', 0.3, 'd_stop', 0.15, 'w_ref', 3, 'kp', 250, 'kd', 6, 'qs', repmat([0; 0.8; -1.5], 4, 1), ...
    'gx', [linspace(-0.6, 0.9, 16); linspace(-0.9, 0.6, 16)], 'gy', [-0.25 0 0.25], 'r_foot', p.r_foot, 'guard', p.guard, 'cup', p.cup);
files = {'stairPolicy.mat', 'stairPolicyDown.mat'};
for i = 1:2
    f = load(fullfile(projectRoot(), 'models', 'rl', files{i})); n = struct();
    for k = 1:4, n.(sprintf('W%d', k)) = double(f.(sprintf('W%d', k))); n.(sprintf('b%d', k)) = double(f.(sprintf('b%d', k))(:)); end
    if i == 1, R.net = [n n]; else, R.net(2) = n; end      % same sizes: one network step in the controller for both
end
end
