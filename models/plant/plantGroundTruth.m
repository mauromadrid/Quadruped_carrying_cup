function g = plantGroundTruth(t, q, qd, tau_motor, base, feet, fc, tcp, trunk_contact, com, cup, xs, so, xb, co, P)
%PLANTGROUNDTRUTH Build GroundTruthBus from the Simscape measurements.
%   base = [Q_WB(4); p(3); v_W(3); w_W(3); a_W(3)] of base_link
%   feet = [p_feet(12); v_feet(12)] (sphere centres, W, FR FL RR RL)
%   fc   = foot contact forces [3x4] flattened, W
%   tcp  = [Q_WG(4); p(3); v_W(3); w_W(3)] of gripperStator
%   com  = whole-robot CoM, W
%   cup  = [Q_WC(4); p(3); v_W(3); w_W(3); a_W(3)] of the cup frame
%   xs   = slosh state [psi(2); s(2)], so = plantSlosh output [f_C; psi_eq; rise]
%   xb   = ball [p(3); v(3); live; last event code; spin(3)] (Ball block, one step old)
%   co   = pick-up cup [latched; p(3); q(4); paddle] (CupObject block, one step old)
%        co(9): the paddle was picked up from its stand (plantPaddleObject)
%#codegen
P.paddle_held = P.paddle_held || co(9) > 0.5;
g = P.gt0;
g.t = t;
g.valid = true;

R = quatToR(base(1:4));
s = g.state;
s.t = t;
s.valid = true;
s.source = StateSourceType.GT;
s.p_WB = base(5:7);
s.q_WB = base(1:4);
s.v_WB = base(8:10);
s.w_B = R' * base(11:13);
s.a_WB = base(14:16);
s.q = q(1:18);
s.qd = qd(1:18);
s.gripper_q = -q(19);
s.p_feet = reshape(feet(1:12), 3, 4);
s.v_feet = reshape(feet(13:24), 3, 4);
F = reshape(fc, 3, 4);
s.contact = (F(3, :) > 1)';
s.contact_prob = double(s.contact);
Rg = quatToR(tcp(1:4));
r = Rg * P.tcp_offset;
s.p_tcp = tcp(5:7) + r;
s.q_tcp = tcp(1:4);
w = tcp(11:13);
s.twist_tcp = [tcp(8:10) + cross(w, r); w];
s.held_object = ObjectId.NONE;
if P.paddle_held
    s.held_object = ObjectId.PADDLE;
end
s.com_W = com;
g.state = s;

Rc = quatToR(cup(1:4));
fW = cup(14:16) - [0; 0; -P.g];                  % specific force, W
g.cup.t = t;
g.cup.valid = true;
g.cup.active = P.cup.held;
g.cup.p_cup = cup(5:7);
g.cup.q_cup = cup(1:4);
g.cup.f_spec_cup = fW;
g.cup.waiter_err = atan2(norm(cross(Rc(:, 3), fW)), dot(Rc(:, 3), fW));
g.cup.slosh_ang = xs(1:2);
g.cup.slosh_rate = xs(3:4) - Rc(:, 1:2)' * cup(11:13);   % psi_dot = s - Omega
g.cup.wall_rise_est = so(6);
g.cup.spill_margin_est = 1 - so(6) / P.cup.freeboard;

g.f_contact = F;
vxy = s.v_feet(1:2, :);
g.foot_slip = (sqrt(sum(vxy .^ 2, 1)) .* double(s.contact'))';
g.nonfoot_contact = trunk_contact > 0.5 || trunkInTerrain(base(5:7), R, P);
g.arm_contact = false;
g.swing_collision_count = int32(0);
g.tau_applied = tau_motor(1:18);
g.terrain_h_feet = terrainHeight(s.p_feet, P.env);
g.q_obj = repmat([1; 0; 0; 0], 1, 3);
% fun task: ball and paddle (blade centre)
g.p_ball = xb(1:3);
g.v_ball = xb(4:6);
g.w_ball = xb(9:11);
g.ball_event = BallEvent(int32(xb(8)));
if P.paddle_held
    g.p_obj(:, 2) = s.p_tcp + Rg * P.paddle.offset(:);
    g.q_obj(:, 2) = s.q_tcp;
end
if P.cup.held
    g.p_obj(:, 1) = cup(5:7);
    g.q_obj(:, 1) = cup(1:4);
    s.held_object = ObjectId.CUP;
end
% pick-up (CUP-08): the cup on the pedestal until the grasp latches
if P.pick
    lat = co(1) > 0.5;
    g.p_obj(:, 1) = co(2:4);
    g.q_obj(:, 1) = co(5:8);
    g.p_obj(:, 3) = [P.ped(1); P.ped(2); P.ped(3)];
    g.q_obj(:, 3) = [cos(P.ped(4) / 2); 0; 0; sin(P.ped(4) / 2)];
    g.cup.active = lat;
    if lat
        s.held_object = ObjectId.CUP;
    else
        g.cup.p_cup = co(2:4);
        g.cup.q_cup = co(5:8);
        g.cup.f_spec_cup = [0; 0; P.g];
        g.cup.waiter_err = 0;
    end
end
g.state = s;
end

function h = terrainHeight(pf, E)
% Highest brick top under each foot (xy inside the brick footprint).
h = zeros(4, 1);
for f = 1:4
    best = -inf;
    for b = 1:numel(E.top)
        if pf(1, f) >= E.x0(b) && pf(1, f) <= E.x1(b) && pf(2, f) >= E.y0(b) && pf(2, f) <= E.y1(b)
            best = max(best, E.top(b));
        end
    end
    if isinf(best), best = 0; end
    h(f) = best;
end
end

function hit = trunkInTerrain(p, R, P)
% Kinematic non-foot contact: a corner of the trunk collision box inside a
% terrain brick (the plant only has physical trunk contact with the floor).
hit = false;
h = P.trunk_box / 2;
E = P.env;
for i = [-1 1]
    for j = [-1 1]
        for k = [-1 1]
            c = p + R * [i * h(1); j * h(2); k * h(3)];
            for b = 1:numel(E.top)
                if c(1) >= E.x0(b) && c(1) <= E.x1(b) && c(2) >= E.y0(b) && c(2) <= E.y1(b) && c(3) <= E.top(b)
                    hit = true;
                end
            end
        end
    end
end
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
