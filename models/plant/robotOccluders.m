function [seg, box] = robotOccluders(q18, pB, RB, armPts)
%ROBOTOCCLUDERS Own-body shapes that block the lidars: trunk box, legs and arm as capsules (W).
%   q18 joint angles (contract order), pB, RB base pose, armPts [3 x K] W
%   points along the arm from its mount to the TCP (plant: mount and TCP;
%   offline studies: armChainFK). seg [k x 7] = [a b radius].
%#codegen
K = size(armPts, 2);
seg = zeros(8 + K - 1, 7);
k = 0;
for i = 1:4
    Pl = legPoints(q18(3*i-2:3*i), i);
    W = RB * Pl + pB(:);
    for j = 2:3
        k = k + 1;
        seg(k, :) = [W(:, j)' W(:, j+1)' 0.045];
    end
end
for j = 1:K - 1
    k = k + 1;
    seg(k, :) = [armPts(:, j)' armPts(:, j+1)' 0.055];
end
box.c = pB(:);
box.R = RB;
box.h = [0.25; 0.14; 0.075];
end