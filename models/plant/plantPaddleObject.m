function lat = plantPaddleObject(lat, g, P)
%PLANTPADDLEOBJECT Paddle on its stand until the grasp latches (mission, before the game).
%   The handle stands at P.pad_stand [x y z yaw], W (known to the mission, not
%   randomised). It latches with the TCP within P.pad_tol of it, the hand upright
%   within P.cup.grip_ang and the gripper closed below P.cup.grip_closed; from then
%   on the paddle frame is the TCP frame, as when it is held from the start. No
%   contact model, as for the cup (plantCupObject).
%#codegen
s = g.state;
q = s.q_tcp;
up = 1 - 2 * (q(2)^2 + q(3)^2);              % hand axis against the vertical
if P.pick && norm(s.p_tcp - P.pad_stand(1:3)') < P.pad_tol && up > cos(P.cup.grip_ang) && s.gripper_q < P.cup.grip_closed
    lat = true;
end
end
