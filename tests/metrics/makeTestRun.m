function run = makeTestRun(n, dt)
%MAKETESTRUN Synthetic run struct (metrics.loadRun layout) of a robot standing still.
%   run = makeTestRun(n, dt): n samples at dt seconds, cup held, upright,
%   calm water, robot standing on flat ground. Tests edit fields from here.
arguments
    n (1,1) double = 101
    dt (1,1) double = 0.01
end
p = defaultParams();
t = (0:n-1).' * dt;
h = p.robot.base_height_stand;

st.p_WB = repmat([0 0 h], n, 1);
st.q_WB = repmat([1 0 0 0], n, 1);
feet = [0.33 0.33 -0.33 -0.33; -0.15 0.15 -0.15 0.15; 0.03 0.03 0.03 0.03];
st.p_feet = repmat(reshape(feet, [1 3 4]), n, 1, 1);

cup.active = true(n, 1);
cup.q_cup = repmat([1 0 0 0], n, 1);
cup.f_spec_cup = repmat([0 0 p.g], n, 1);
cup.wall_rise_est = zeros(n, 1);

gt.t = t;
gt.state = st;
gt.cup = cup;
gt.nonfoot_contact = false(n, 1);
gt.terrain_h_feet = zeros(n, 4);

run.gt = gt;
run.scenario = struct('t', 0, 'env', int32(1));
end
