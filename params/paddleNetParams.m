function N = paddleNetParams()
%PADDLENETPARAMS Weights of paddleBounce from paddleNetWeights.mat (tools/tennis/rubbernet.py).
f = load('paddleNetWeights.mat');
N = struct('W1', double(f.W1), 'W2', double(f.W2), 'W3', double(f.W3), 'b1', double(f.b1(:)), 'b2', double(f.b2(:)), 'b3', double(f.b3(:)), ...
    'mu', double(f.mu(:)), 'sd', double(f.sd(:)), 'lo', double(f.lo(:)), 'hi', double(f.hi(:)), 'soft', [1; 0.5; 2], ...
    'e', [0.86; -0.018], 'mu_fit', 0.70, 'grip_fit', 0.66);
end
