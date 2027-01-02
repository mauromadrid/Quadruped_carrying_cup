function P = plantWithRun(P, RT)
%PLANTWITHRUN Plant parameters P with the per-run values RT (plantRun.m).
%#codegen
P.env = RT.env;
P.tab = RT.tab;                              % table [on, height of its top]
P.cup.held = RT.held > 0.5;
P.paddle_held = RT.paddle > 0.5;
P.noise_on = RT.noise_on > 0.5;
P.noise_seed = RT.noise_seed;
P.pick = RT.pick > 0.5;
P.ped = RT.ped;
P.pick_mass = RT.pick_mass;
P.pad_slip = RT.pad_slip;
end