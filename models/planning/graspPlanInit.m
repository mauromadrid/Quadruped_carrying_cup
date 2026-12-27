function g = graspPlanInit()
%GRASPPLANINIT State of graspPlan before the pick-up starts.
%#codegen
g.init = false;
g.phase = 0;              % 0 look, 1 pre-grasp, 2 in, 3 close, 4 lift, 5 done
g.t0 = 0;                 % start of the current phase
g.p0 = zeros(3, 1);       % TCP at the start of the phase, W
g.q0 = [1; 0; 0; 0];
g.p1 = zeros(3, 1);       % phase goal
g.q1 = [1; 0; 0; 0];
g.grip = zeros(3, 1);     % grip point used (cup estimate when the approach started)
g.a = [1; 0; 0];          % approach direction, horizontal
g.tries = 0;              % pick-ups that came up empty
g.t_closed = 0;           % time the gripper has been closed
end