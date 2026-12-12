function [hip, sy, l1, l2, l3] = legGeom(leg)
%LEGGEOM B2 leg geometry from the URDF, leg 1..4 = FR FL RR RL (base frame).
%   hip: hip (abduction) joint origin, sy: +1 left, -1 right, l1: thigh
%   joint offset along y, l2: thigh, l3: calf (calf joint to foot centre).
%#codegen
sx = [1 1 -1 -1];
syv = [-1 1 -1 1];
sy = syv(leg);
hip = [sx(leg) * 0.3285; sy * 0.072; 0];
l1 = 0.11973;
l2 = 0.35;
l3 = 0.35;
end