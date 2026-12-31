function s = rlLegsInit(ee)
%RLLEGSINIT State of the learned leg controller (rlLegs.m, rlCup.m). ee: any EeRefBus value.
%#codegen
s.on = false;                 % the policy has taken over the legs
s.t_off = -10; s.q_des = zeros(12, 1);                        % s, when it gave them back; its last joint targets
s.t_next = 0; s.a = zeros(12, 1);                             % s, next network step; its last output
s.goal = [inf; inf]; s.k = 1;                                 % the goal and its network: 1 forward (up), 2 backward (down)
s.guard = stairGuardInit(); s.z0 = 0; s.init = false;         % last good stair model; ground height before one is seen
s.cup_on = false; s.go = false; s.cup_next = 0;               % cup path running; arm unfolded; s, its next step
s.led = false; s.rel = false; s.t_rel = 0;                    % the learned legs walked; the cup moves over to the planner's path since t_rel (s)
s.dp = zeros(3, 1); s.q0 = [1; 0; 0; 0];                      % from this offset (m) and hand orientation
s.x = zeros(4, 1); s.v = zeros(4, 1);                         % smoothed base position and yaw, their rates
s.cup = cupPlanInit(); s.e = ee;
end
