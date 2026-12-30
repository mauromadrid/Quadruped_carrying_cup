function z = tableHeight(G, est, r)
%TABLEHEIGHT Height of the table's top in the estimator's world frame.
%   z = tableHeight(G, est, r): G.h above the ground the robot stands on (mean of the
%   feet, sphere radius r). Table and robot stand on the same floor; the estimated height
%   itself is 25 to 38 mm off after the stairs, and with a table fixed at z = G.h
%   the ball's bounce would be planned that much too low.
%#codegen
z = G.h + mean(est.p_feet(3, :)) - r;
end
