function [lat, n] = plantPaddleObject(lat, g, P, n)
%PLANTPADDLEOBJECT Paddle on its stand until the grasp latches (mission, before the game).
%   The handle lies at P.pad_stand [x y z yaw], W (the mission knows the place, the
%   robot looks for it with the wrist camera, paddleFind; not randomised). It
%   latches with the TCP within P.pad_tol of it, the hand upright and along the
%   handle within P.cup.grip_ang and the gripper closed below P.cup.grip_closed; from then
%   on the paddle frame is the TCP frame, as when it is held from the start. No
%   contact model, as for the cup (plantCupObject).
%   n: [times the gripper closed; it is closed]. The handle slips out of the first
%   P.pad_slip closings (test of the second try; 0 in every normal run).
%#codegen
if nargin < 4, n = [0; 0]; end
s = g.state;
q = s.q_tcp;
closed = s.gripper_q < P.cup.grip_closed;
if closed && n(2) < 0.5 && norm(s.p_tcp - P.pad_stand(1:3)') < 0.1, n(1) = n(1) + 1; end   % closed at the stand
n(2) = double(closed);
up = 1 - 2 * (q(2)^2 + q(3)^2);              % hand axis against the vertical
yaw = atan2(2 * (q(1) * q(4) + q(2) * q(3)), 1 - 2 * (q(3)^2 + q(4)^2)) - P.pad_stand(4);
if P.pick && norm(s.p_tcp - P.pad_stand(1:3)') < P.pad_tol && up > cos(P.cup.grip_ang) && cos(yaw) > cos(P.cup.grip_ang) ...
        && closed && n(1) > P.pad_slip
    lat = true;
end
end
