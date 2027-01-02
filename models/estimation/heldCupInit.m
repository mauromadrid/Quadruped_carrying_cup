function h = heldCupInit()
%HELDCUPINIT Start state of heldCup: held mass (kg, filtered), cup and paddle
%   flags, more than the paddle held before, hand velocity (m/s, filtered), time the gripper has been closed and the hand at rest (s).
%#codegen
h = struct('m', 0, 'on', false, 'pad', false, 'big', false, 'v', zeros(3, 1), 'tc', 0, 'ts', 0);
end
