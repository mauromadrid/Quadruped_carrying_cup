function [Rf, f] = playFrame(G)
%PLAYFRAME Frame in which the table lies along x (G: params.table).
%   [Rf, f] = playFrame(G): G.frame = [x y yaw], W, is where the play frame
%   stands; the table's near edge G.x0 and centre line G.y0 are given in it.
%   A point: p_W = f + Rf * p; a direction: v_W = Rf * v. z is the same in both.
%#codegen
c = cos(G.frame(3)); s = sin(G.frame(3));
Rf = [c, -s, 0; s, c, 0; 0, 0, 1];
f = [G.frame(1); G.frame(2); 0];
end
