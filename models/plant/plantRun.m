function RT = plantRun(env, held)
%PLANTRUN Per-run values of the plant: terrain bricks and cup in the gripper.
%   RT = plantRun('S17', true) is passed to b2z1_plant as its model argument
%   RT, so a run can change environment or cup without recompiling the plant.
%   Everything else is fixed at compile time in plantParams.m.
arguments
    env (1,:) char = 'FLAT'    % FLAT | S17 | S20 | MISSION
    held (1,1) logical = false % cup with water held at the TCP
end
P = plantParams();
RT.env = envGeometry(env, P.env_n_max);
for b = 1:size(RT.env.pos, 1)
    % One field per brick: Simscape run-time parameters cannot be indexed.
    RT.(sprintf('pos%d', b)) = RT.env.pos(b, :);
    RT.(sprintf('size%d', b)) = RT.env.size(b, :);
end
RT.held = double(held);
RT.cup_mass = P.cup.mass * RT.held;
RT.cup_com = P.cup.com' * RT.held;
RT.cup_moi = P.cup.moi * RT.held;
end