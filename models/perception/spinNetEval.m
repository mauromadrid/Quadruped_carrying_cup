function w = spinNetEval(x, N)
%SPINNETEVAL Network of spinNet: 181 inputs, 256 and 128 rectified units, spin (rad/s) in the play frame before and after the bounce.
%#codegen
a = (x(:) - N.mu) ./ N.sd;
a = max(N.W1 * a + N.b1, 0);
a = max(N.W2 * a + N.b2, 0);
w = 100 * min(max(N.W3 * a + N.b3, -N.lim), N.lim);
end
