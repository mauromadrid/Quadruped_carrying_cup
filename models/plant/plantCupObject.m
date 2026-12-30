function [lat, pc, qc, rest] = plantCupObject(lat, g, P, rest)
%PLANTCUPOBJECT Cup of the pick-up (CUP-08): on the pedestal until the grasp latches.
%   lat: latched (cup welded to the hand). Before the latch the cup stands on
%   the pedestal top (pose P.ped = [x y top_z yaw]); the grasp latches when the
%   TCP is within P.cup.grip_tol of the cup's grip point, the hand axis (TCP z,
%   the held cup's axis) within P.cup.grip_ang of vertical and the gripper
%   closed below P.cup.grip_closed. After the latch the cup frame is the TCP
%   frame (as for a cup held from the start). There is no contact between the
%   fingers and the cup: the latch stands for a successful grasp, which
%   CUP-08 judges from these same conditions.
%   rest = [x; y; z; yaw; dropped]: where the free cup is (default: on the
%   pedestal). The gripper opening past P.cup.grip_open lets a latched cup go: it
%   stands on the pedestal if it is over it by its whole bottom, no more than
%   P.cup.place_drop above and P.cup.place_in inside the top, and upright within
%   P.cup.place_ang; else it is dropped, lies on the floor (dropped = 1) and cannot be
%   gripped again. No contact model: a cup pushed further into the pedestal counts as dropped.
%   pc, qc: cup frame (grip point) position and orientation [w x y z], W.
%#codegen
if nargin < 4, rest = [P.ped(1); P.ped(2); P.ped(3) + P.cup.grip_height; P.ped(4); 0]; end
pc = rest(1:3);
qc = [cos(rest(4) / 2); 0; 0; sin(rest(4) / 2)];
if ~P.pick
    lat = false;
    return
end
s = g.state;
Rg = quatToR(s.q_tcp);
if lat && s.gripper_q > P.cup.grip_open
    lat = false;
    top = P.ped(3) + P.cup.grip_height;
    c = cos(P.ped(4)); sn = sin(P.ped(4));
    d = [c, sn; -sn, c] * (s.p_tcp(1:2) - [P.ped(1); P.ped(2)]);
    in = P.pedestal.size(:) / 2 - P.cup.outer_radius;
    stands = all(abs(d) < in) && s.p_tcp(3) - top < P.cup.place_drop && top - s.p_tcp(3) < P.cup.place_in ...
        && Rg(3, 3) > cos(P.cup.place_ang);
    yaw = atan2(Rg(2, 1), Rg(1, 1));
    if stands
        rest = [s.p_tcp(1); s.p_tcp(2); top; yaw; 0];
    else
        rest = [s.p_tcp(1); s.p_tcp(2); P.cup.outer_radius; yaw; 1];
    end
    pc = rest(1:3); qc = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
elseif ~lat && rest(5) < 0.5 && norm(s.p_tcp - pc) < P.cup.grip_tol && Rg(3, 3) > cos(P.cup.grip_ang) ...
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