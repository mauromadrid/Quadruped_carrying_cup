function N = spinNetParams()
%SPINNETPARAMS Weights of spinNet from spinNetWeights.mat (transposed: columns in).
f = load('spinNetWeights.mat');
N = struct('W1', double(f.W1'), 'W2', double(f.W2'), 'W3', double(f.W3'), 'b1', double(f.b1(:)), 'b2', double(f.b2(:)), 'b3', double(f.b3(:)), ...
    'mu', double(f.mu(:)), 'sd', double(f.sd(:)), 'lim', [0.5; 1.5; 1.5; 1; 2; 1.5], 'n_min', 12, 'x_min', 0);
end
