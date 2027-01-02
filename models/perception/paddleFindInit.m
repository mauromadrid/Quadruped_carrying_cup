function s = paddleFindInit()
%PADDLEFINDINIT Start state of paddleFind: the paddle's track.
%   n, p, a   frames in the running mean (P.n_avg at most), blade centre (m, W)
%             and direction from the handle to the blade (unit vector, horizontal)
%   miss      frames in a row without a paddle where it should be in view
%   still     frames in a row with the hand at rest
%#codegen
s = struct('n', 0, 'p', zeros(3, 1), 'a', [1; 0; 0], 'miss', 0, 'still', 0);
end
