function P = plantWithRun(P, RT)
%PLANTWITHRUN Plant parameters P with the per-run values RT (plantRun.m).
%#codegen
P.env = RT.env;
P.cup.held = RT.held > 0.5;
P.paddle_held = RT.paddle > 0.5;
P.noise_on = RT.noise_on > 0.5;
P.noise_seed = RT.noise_seed;
end