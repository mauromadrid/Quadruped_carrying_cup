function [lat, pc, qc] = plantCupObject(lat, g, P)
%PLANTCUPOBJECT Cup of the pick-up (CUP-08): on the pedestal until the grasp latches.
%   lat: latched (cup welded to the hand). Before the latch the cup stands on
%   the pedestal top (pose P.ped = [x y top_z yaw]); the grasp latches when the
%   TCP is within P.cup.grip_tol of the cup's grip point, the hand axis (TCP z,
%   the held cup's axis) within P.cup.grip_ang of vertical and the gripper
%   closed below P.cup.grip_closed. After the latch the cup frame is the TCP
%   frame (as for a cup held from the start). There is no contact between the
%   fingers and the cup: the latch stands for a successful grasp, which
%   CUP-08 judges from these same conditions.
%   pc, qc: cup frame (grip point) position and orientation [w x y z], W.
%#codegen
pc = [P.ped(1); P.ped(2); P.ped(3) + P.cup.grip_height];
qc = [cos(P.ped(4) / 2); 0; 0; sin(P.ped(4) / 2)];
if ~P.pick
    lat = false;
    return
end
s = g.state;
Rg = quatToR(s.q_tcp);
if ~lat && norm(s.p_tcp - pc) < P.cup.grip_tol && Rg(3, 3) > cos(P.cup.grip_ang) ...
        && s.gripper_q < P.cup.grip_closed
    lat = true;
end
if lat
    pc = s.p_tcp;
    qc = s.q_tcp;
end
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end