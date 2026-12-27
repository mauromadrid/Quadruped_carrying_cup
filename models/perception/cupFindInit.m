function s = cupFindInit()
%CUPFINDINIT Start state of cupFind: the cup's track and its rival.
%   n, p    frames in the running mean (P.n_avg at most) and its position (m, W)
%   nr, pr  the same for sightings further than P.jump from p: they take over
%           once they are more than n
%#codegen
s = struct('n', 0, 'p', zeros(3, 1), 'nr', 0, 'pr', zeros(3, 1));
end
