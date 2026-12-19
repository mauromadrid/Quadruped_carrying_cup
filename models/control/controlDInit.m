function s = controlDInit()
%CONTROLDINIT State of controller D before its first step.
%#codegen
s.init = false;
s.swing = false(4, 1);
s.p_st = zeros(3, 4);     % stance foot anchor, W (latched at touchdown)
s.p_lo = zeros(3, 4);     % liftoff point, W
s.p_tgt = zeros(3, 4);    % swing target, W (frozen late in swing)
s.wait = false(4, 1);     % planned touchdown passed, foot not on the ground yet
s.t_wait = zeros(4, 1);    % when that wait started (s)
s.p_wait = zeros(3, 4);    % where the foot was then, W
s.t_st = -10 * ones(4, 1); % when each foot last started to carry load (s)
s.f_qp = zeros(3, 4);      % foot forces of the last force QP, W (controller W)
s.qd_sw = zeros(12, 1);    % last swing joint speed feedforward (for its rate)
end