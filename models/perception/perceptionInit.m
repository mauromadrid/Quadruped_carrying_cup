function s = perceptionInit(n)
%PERCEPTIONINIT Elevation map state (n x n cells) before the first frame.
%#codegen
s.init = false;
s.origin = zeros(2, 1);
s.top = zeros(n, n, 'single');      % sum of the points in the top band
s.ntop = zeros(n, n, 'single');
s.cand = zeros(n, n, 'single');     % a higher surface seen in the cell, not yet confirmed
s.ncand = zeros(n, n, 'single');
s.cnt = zeros(n, n, 'single');
s.sum = zeros(n, n, 'single');
s.sum2 = zeros(n, n, 'single');
s.map_id = int32(0);
end