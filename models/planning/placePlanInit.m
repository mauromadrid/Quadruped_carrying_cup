function g = placePlanInit()
%PLACEPLANINIT State of placePlan before the cup is put down.
%#codegen
g.init = false;
g.phase = 0;              % 0 above, 1 down, 2 at rest, 3 open, 4 back, 5 up, 6 done
g.t0 = 0;
g.p0 = zeros(3, 1); g.q0 = [1; 0; 0; 0];
g.p1 = zeros(3, 1); g.q1 = [1; 0; 0; 0];
g.a = [1; 0; 0];          % horizontal, from the base to the spot
g.t_open = 0;             % time the gripper has been open
end
