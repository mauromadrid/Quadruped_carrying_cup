function [all3, spread] = cellSpread(h, obs)
%CELLSPREAD 3x3 neighbourhood of every map cell: all3 = all nine cells are
%   observed, spread = highest minus lowest of them (0 where all3 is false).
%#codegen
n = size(h, 1);
all3 = false(n, n); spread = zeros(n, n, 'like', h);
for j = 2:n - 1
    for i = 2:n - 1
        if ~obs(i, j), continue, end
        mx = h(i, j); mn = mx; ok = true;
        for c = j - 1:j + 1
            for r = i - 1:i + 1
                if ~obs(r, c), ok = false; end
                if h(r, c) > mx, mx = h(r, c); end
                if h(r, c) < mn, mn = h(r, c); end
            end
        end
        if ok, all3(i, j) = true; spread(i, j) = mx - mn; end
    end
end
end
