function B = shinBoxes()
%SHINBOXES Collision boxes of the B2 calf link (robot/b2z1.urdf), calf frame.
%   One row per box: centre x, centre z, pitch (rad), size x, y, z (m). Centres have y = 0.
B = [-0.002 -0.030 1.20 0.10 0.0245 0.018
      0.022 -0.100 1.35 0.10 0.0245 0.018
      0.036 -0.225 1.53 0.15 0.0245 0.015
      0.023 -0.310 2.00 0.05 0.0280 0.035];
end
