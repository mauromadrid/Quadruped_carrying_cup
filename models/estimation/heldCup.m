function [h, est] = heldCup(h, s, est, E)
%HELDCUP Is the cup, or the paddle, in the hand? From the arm joint torques (CUP-08).
%   The torques of joints 2 to 4 that the empty arm's own weight does not
%   explain (armGravity), fitted with a mass at the cup's place in the hand:
%   the held mass h.m, low-pass filtered (E.held.tau; the arm's acceleration
%   and joint friction are left out and average out). The cup counts as held
%   with the gripper closed and more than E.held.m_on; until it is less than
%   E.held.m_off or the gripper opens. Sets est.held_object.
%   The paddle (0.15 kg) is lighter than the error of a moving arm (up to 0.3 kg),
%   so it is weighed at rest: the hand slower than E.held.v_still (low-pass filtered,
%   the encoders are noisy) for t_still and the gripper closed for t_closed. Between
%   E.held.pad(1) and pad(2) kg it is the paddle, until the gripper opens or at rest less
%   than pad_off is left; not if the hand held more before (the cup). While the hand
%   moves the last answer stays.
%   h: state, heldCupInit().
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
    h.m = 0; h.on = false; h.pad = false; h.big = false; h.tc = 0; h.ts = 0;
elseif den > K.den_min                          % the hand is far enough out to weigh
    h.m = h.m + E.dt / K.tau * ((u(2:4)' * r(2:4)) / den - h.m);
    if h.m > K.m_on
        h.on = true;
    elseif h.m < K.m_off
        h.on = false;
    end
end
h.v = h.v + E.dt / K.tau_v * (est.twist_tcp(1:3) - h.v);
if s.gripper_q < K.closed
    h.tc = h.tc + E.dt;
    h.big = h.big || (~h.pad && h.m >= K.pad(2));
    h.ts = (h.ts + E.dt) * double(norm(h.v) < K.v_still);
    if h.tc > K.t_closed && h.ts > K.t_still && den > K.den_min
        h.pad = ~h.big && h.m > K.pad(1) - (K.pad(1) - K.pad_off) * double(h.pad);
    end
end
if h.pad
    est.held_object = ObjectId.PADDLE;
elseif h.on
    est.held_object = ObjectId.CUP;
end
end

function R = quatToR(q)
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
