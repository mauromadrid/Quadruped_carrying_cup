function [ee, g] = graspPlan(g, t, est, obj, K, ee)
%GRASPPLAN TCP path of the pick-up (CUP-08, arm task GRASP), standing.
%   0 look: the hand moves above and behind where the cup is expected
%     (K.prior, the pedestal search area), the wrist camera pointed at it,
%     until the camera has the cup (obj.seen(1)) and at least K.t_look;
%   1 pre-grasp: K.d_pre behind and K.h_pre above the grip point, hand
%     upright (TCP z up, TCP x along the approach a, horizontal from the base
%     to the cup);
%   2 in: to the grip point;
%   3 close: held there while Mission closes the gripper, until the gripper
%     has been closed (est.gripper_q < K.closed) for K.t_close;
%   4 lift: K.lift straight up; if the arm torques do not show the cup
%     K.t_check after that (est.held_object, heldCup), the hand is empty: back
%     to 0 with an open hand, K.n_try pick-ups at most;
%   5 carry: to the cup carry position K.home (from the base, turned with its
%     heading), hand upright, over K.t_move, so the carry task (CARRY_CUP)
%     starts where the hand already is; then 6 done (held).
%   Each move is a minimum-jerk blend of position and orientation (slerp) over
%   its duration; the reference carries its velocity in ee.twist.
%   The paddle is picked up the same way (planningStep: obj slot 1 is then the
%   paddle, K.any: whatever weighs in the hand counts as held).
%   The grip point is the camera's estimate taken when phase 1 starts, and
%   again when phase 2 starts, if it moved less than K.regrip (the camera looks
%   along the hand, so closer in it may lose the cup).
%#codegen
if ~g.init
    g.init = true;
    g.phase = 0;
    g.t0 = t;
    g.p0 = est.p_tcp(:);
    g.q0 = est.q_tcp(:);
    c = K.prior(:);
    [g.p1, g.q1] = lookPose(c, est, K);
    g.t_closed = 0;
    g.tries = 0;
end
dur = [K.t_look, K.t_pre, K.t_in, inf, K.t_lift, K.t_move, inf];
el = t - g.t0;
switch g.phase
    case 0
        if obj.seen(1)
            [g.p1, g.q1] = lookPose(obj.p(:, 1), est, K);   % keep looking at the cup as it is seen
        end
        % after a miss: K.t_fresh longer, the camera looks again and forgets a cup that is gone
        if el >= K.t_look + K.t_fresh * double(g.tries > 0) && obj.seen(1)
            g.grip = obj.p(:, 1);
            d = g.grip(1:2) - est.p_WB(1:2);
            g.a = [d / max(norm(d), 1e-6); 0];
            g = nextPhase(g, t, K.d_pre, K.h_pre);
        end
    case 1
        if el >= dur(2)
            % the hand has come closer since: the newest position, unless it is another object.
            % With the one from the start of this phase, 2.4 cm off, the hand closed beside the cup (EKF seed 20)
            if obj.seen(1) && norm(obj.p(:, 1) - g.grip) < K.regrip, g.grip = obj.p(:, 1); end
            g = nextPhase(g, t, 0, 0);
        end
    case 2
        if el >= dur(3)
            g.phase = 3; g.t0 = t; g.p0 = g.p1; g.q0 = g.q1;
        end
    case 3
        if est.gripper_q < K.closed
            g.t_closed = g.t_closed + K.dt;
        end
        if g.t_closed >= K.t_close
            g.phase = 4; g.t0 = t; g.p0 = g.p1; g.q0 = g.q1;
            g.p1 = g.p1 + [0; 0; K.lift];
        end
    case 4
        held = est.held_object == ObjectId.CUP || (K.any && est.held_object ~= ObjectId.NONE);
        if el >= dur(5) + K.t_check && ~held && g.tries < K.n_try - 1
            g.tries = g.tries + 1;
            g.phase = 0; g.t0 = t; g.p0 = g.p1; g.q0 = g.q1; g.t_closed = 0;
            c = K.prior(:);
            if obj.seen(1), c = obj.p(:, 1); end
            [g.p1, g.q1] = lookPose(c, est, K);
        elseif el >= dur(5) && held
            g.phase = 5; g.t0 = t; g.p0 = g.p1; g.q0 = g.q1;
            qb = est.q_WB(:);
            yaw = atan2(2 * (qb(1) * qb(4) + qb(2) * qb(3)), 1 - 2 * (qb(3)^2 + qb(4)^2));
            Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
            g.p1 = est.p_WB(:) + Rz * K.home(:);
            g.q1 = quatFromR(Rz);
        end
    case 5
        if el >= dur(6)
            g.phase = 6; g.t0 = t; g.p0 = g.p1; g.q0 = g.q1;
        end
end
el = t - g.t0;
T = dur(g.phase + 1);
if g.phase == 3 || g.phase == 6
    T = 1;  el = 1;                         % holding
end
u = min(max(el / T, 0), 1);
b = u^3 * (10 - 15 * u + 6 * u^2);
bd = 30 * u^2 * (1 - u)^2 / T;
if el >= T, bd = 0; end
ee.task = EeTask.GRASP;
ee.p = g.p0 + b * (g.p1 - g.p0);
ee.q = slerp(g.q0, g.q1, b);
ee.twist = [bd * (g.p1 - g.p0); zeros(3, 1)];
ee.acc = zeros(6, 1);
ee.t_hit = double(g.phase);                 % phase, for logging
end

function g = nextPhase(g, t, dBack, dUp)
% Next approach phase toward the grip point, hand upright; it starts from the
% last phase's goal (where the reference is).
g.phase = g.phase + 1;
g.t0 = t;
g.p0 = g.p1; g.q0 = g.q1;
g.p1 = g.grip - dBack * g.a + [0; 0; dUp];
x = g.a; z = [0; 0; 1];
g.q1 = quatFromR([x, cross(z, x), z]);
end

function [p, q] = lookPose(c, est, K)
% Hand above and behind the cup, TCP x (the camera axis) pointed at it.
d = c(1:2) - est.p_WB(1:2);
a = [d / max(norm(d), 1e-6); 0];
p = c - K.d_look * a + [0; 0; K.h_look];
x = c - p - K.wrist(:);                     % roughly from the camera to the cup
x = x / norm(x);
y = cross([0; 0; 1], x); y = y / norm(y);
z = cross(x, y);
q = quatFromR([x, y, z]);
end

function q = slerp(a, b, u)
if a' * b < 0, b = -b; end
c = min(a' * b, 1);
th = acos(c);
if th < 1e-6
    q = a + u * (b - a);
else
    q = (sin((1 - u) * th) * a + sin(u * th) * b) / sin(th);
end
q = q / norm(q);
end

function q = quatFromR(R)
tr = R(1, 1) + R(2, 2) + R(3, 3);
if tr > 0
    w = sqrt(1 + tr) / 2;
    q = [w; (R(3, 2) - R(2, 3)) / (4 * w); (R(1, 3) - R(3, 1)) / (4 * w); (R(2, 1) - R(1, 2)) / (4 * w)];
elseif R(1, 1) >= R(2, 2) && R(1, 1) >= R(3, 3)
    x = sqrt(max(1 + R(1, 1) - R(2, 2) - R(3, 3), 0)) / 2;
    q = [(R(3, 2) - R(2, 3)) / (4 * x); x; (R(1, 2) + R(2, 1)) / (4 * x); (R(1, 3) + R(3, 1)) / (4 * x)];
elseif R(2, 2) >= R(3, 3)
    y = sqrt(max(1 - R(1, 1) + R(2, 2) - R(3, 3), 0)) / 2;
    q = [(R(1, 3) - R(3, 1)) / (4 * y); (R(1, 2) + R(2, 1)) / (4 * y); y; (R(2, 3) + R(3, 2)) / (4 * y)];
else
    z = sqrt(max(1 - R(1, 1) - R(2, 2) + R(3, 3), 0)) / 2;
    q = [(R(2, 1) - R(1, 2)) / (4 * z); (R(1, 3) + R(3, 1)) / (4 * z); (R(2, 3) + R(3, 2)) / (4 * z); z];
end
q = q / norm(q);
if q(1) < 0, q = -q; end
end