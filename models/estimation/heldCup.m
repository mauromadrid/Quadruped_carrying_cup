function [h, est] = heldCup(h, s, est, E)
%HELDCUP Is the cup in the hand? From the arm joint torques (CUP-08).
%   The torques of joints 2 to 4 that the empty arm's own weight does not
%   explain (armGravity), fitted with a mass at the cup's place in the hand:
%   the held mass h.m, low-pass filtered (E.held.tau; the arm's acceleration
%   and joint friction are left out and average out). The cup counts as held
%   with the gripper closed and more than E.held.m_on; until it is less than
%   E.held.m_off or the gripper opens. Sets est.held_object.
%   h: state, struct('m', 0, 'on', false).
%#codegen
K = E.held;
if ~est.valid, return, end
gB = quatToR(est.q_WB)' * [0; 0; -E.g];
q = s.q(13:18);
tau0 = armGravity(q, gB, 0, K.com);
u = armGravity(q, gB, 1, K.com) - tau0;         % N m per kg held
r = s.tau_meas(13:18) - tau0;
den = u(2:4)' * u(2:4);
if s.gripper_q >= K.closed
    h.m = 0; h.on = false;
elseif den > K.den_min                          % the hand is far enough out to weigh
    h.m = h.m + E.dt / K.tau * ((u(2:4)' * r(2:4)) / den - h.m);
    if h.m > K.m_on
        h.on = true;
    elseif h.m < K.m_off
        h.on = false;
    end
end
if h.on, est.held_object = ObjectId.CUP; end
end

function R = quatToR(q)
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
