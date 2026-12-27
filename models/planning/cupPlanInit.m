function c = cupPlanInit()
%CUPPLANINIT State of the cup path planner (cupPlan.m).
%#codegen
c.init = false;
c.t0 = 0;                 % start of the move to the carry position
c.q0 = zeros(6, 1);       % arm joints at the start
c.e0 = zeros(3, 1);       % start offset of the TCP from its kinematic position, reference base frame
c.ready = false;          % cup at the carry position (walking may start)
c.d = zeros(3, 1);        % slow part of (measured - reference) base position, W
c.p = zeros(3, 1);        % cup path: position, velocity, acceleration, W
c.v = zeros(3, 1);
c.a = zeros(3, 1);
c.z = [0; 0; 1];          % cup axis, W
c.th = 0;                 % smoothed carry pitch (rad) and its rate
c.thd = 0;
c.bk = 0;                 % m, how much closer the cup is carried going down backward, and its rate
c.bkd = 0;
end
