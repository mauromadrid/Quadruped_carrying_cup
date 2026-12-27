function [pc, ok] = plantBallDetect(pBall, live, pB, RB, S, rn, ru)
%PLANTBALLDETECT Ball detection by the body stereo camera at capture time
%   (contracts 2.1): ball centre in the STEREO frame with Gaussian noise of
%   std S.ball_sigma0 + S.ball_sigma_r * range^2 per axis, lost outside the
%   field of view or beyond S.r_max, dropped with probability S.ball_dropout.
%   rn: 3 standard normal draws, ru: one uniform draw (from the caller, so
%   the run is repeatable). The caller delays the output by the latency.
%   Occlusion by the arm and paddle is not modelled.
%#codegen
[pS, RS] = stereoPose(S);
pc = RS' * (RB' * (pBall(:) - pB(:)) - pS);
r = norm(pc);
ok = live > 0.5 && pc(3) > 0.05 && r < S.r_max ...
    && abs(atan2(pc(1), pc(3))) < S.hfov / 2 && abs(atan2(pc(2), pc(3))) < S.vfov / 2 ...
    && ru >= S.ball_dropout;
pc = pc + (S.ball_sigma0 + S.ball_sigma_r * r^2) * rn(:);
if ~ok
    pc = zeros(3, 1);
end
end
