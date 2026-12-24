function s = controlDInit()
%CONTROLDINIT State of controller D before its first step.
%#codegen
s.init = false;
s.swing = false(4, 1);
s.p_st = zeros(3, 4);     % stance foot anchor, W (latched at touchdown)
s.p_lo = zeros(3, 4);     % liftoff point, W
s.p_tgt = zeros(3, 4);    % swing target, W (frozen late in swing)
s.early = false(4, 1);    % landed before the plan on ground higher than planned: standing already
s.wait = false(4, 1);     % planned touchdown passed, foot not on the ground yet
s.t_wait = zeros(4, 1);    % when that wait started (s)
s.p_wait = zeros(3, 4);    % where the foot was then, W
s.mu = 0.4;                % friction limit learned from slipping (controller W)
s.t_ok = 1e9 * ones(4, 1); % last time each foot had contact (s); 1e9: not looked at
s.lost = false(4, 1);      % waiting because a standing foot lost the ground
s.off = zeros(3, 4);       % offset from the swing path of a foot that was held up, W, fading from s.t_off
s.t_off = -10 * ones(4, 1);
s.t_st = -10 * ones(4, 1); % when each foot last started to carry load (s)
s.f_qp = zeros(3, 4);      % foot forces of the last force QP, W (controller W)
s.qd_sw = zeros(12, 1);    % last swing joint speed feedforward (for its rate)
end