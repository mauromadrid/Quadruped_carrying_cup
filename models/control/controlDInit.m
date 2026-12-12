function s = controlDInit()
%CONTROLDINIT State of controller D before its first step.
%#codegen
s.init = false;
s.swing = false(4, 1);
s.p_st = zeros(3, 4);     % stance foot anchor, W (latched at touchdown)
s.p_lo = zeros(3, 4);     % liftoff point, W
s.p_tgt = zeros(3, 4);    % swing target, W (frozen late in swing)
end