function P = planningParams()
%PLANNINGPARAMS Parameters of the planning model (gait clock, footholds, body reference).
%   Gaits (phase convention: leg i is in stance while mod(tau + off_i, 1) < duty):
%     TROT  diagonal pairs FR+RL / FL+RR
%     CRAWL static walk RL -> FL -> RR -> FR, one leg at a time, with a
%           four-leg phase between swings in which the body shifts over the
%           next support triangle.
p = defaultParams();
P.dt = 0.02;                                  % TS_PLAN
P.r_foot = 0.032;
P.h_stand = 0.546;                            % base height above ground, standing
for i = 1:4
    P.p_nom(:, i) = legFK(p.robot.q_stand(3*i-2:3*i), i);   % stand foot position, base frame
end
% Footholds symmetric about the CoM: the stand pose puts all feet 2.6 cm
% behind the hips, so the trot diagonals crossed 2.3 cm behind the CoM and
% each diagonal pair had a ~10 N m roll moment it could not resist (lateral fall
% at 2.4 s). Centre the layout on the measured standing CoM instead.
P.com_B = [-0.0026; 0.0025];                  % m, standing CoM in base frame (arm in posture), from the plant
halfX = mean(abs(P.p_nom(1, :) - mean(P.p_nom(1, :))));
halfY = mean(abs(P.p_nom(2, :)));
P.p_nom(1, :) = P.com_B(1) + halfX * [1 1 -1 -1];
P.p_nom(2, :) = P.com_B(2) + halfY * [-1 1 -1 1];
P.trot.period = 0.5;  P.trot.duty = 0.5;  P.trot.off = [0 0.5 0.5 0];
P.trot.apex = 0.08;   P.trot.vmax = 0.5;
P.trot.shift = 0;     P.trot.tau_shift = 0.12;  P.trot.t_start = 0.04;   % same fields as crawl (codegen)
P.crawl.period = 3.2; P.crawl.duty = 0.9; P.crawl.off = [0 0.5 0.25 0.75];   % 0.32 s swings, 0.48 s on four feet between them to shift the body
P.crawl.apex = 0.10;  P.crawl.vmax = 0.06;
P.crawl.shift = 0.8;                          % fraction of the way to the support-triangle centroid
P.crawl.tau_shift = 0.12;                     % s, low-pass of the body shift (world-frame offset from p_ref)
P.crawl.t_start = 0.5;                        % s, body shift before the first liftoff
P.k_goal = 1.0;                               % 1/s, speed per metre to the goal
P.a_max = 0.5;                                % m/s^2
P.scan_yaw = deg2rad(20);                     % scan body-yaw sweep amplitude (coverage study)
P.scan_T = 5;                                 % s, its period
P.scan_ramp = 0.5;                            % s, fade in/out
P.yaw_rate_max = 0.4;                         % rad/s
P.z_rate = 0.15;                              % m/s, stand-up / height change
P.k_raibert = 0.2;                           % s, velocity-error foothold gain
P.t_start = 0.04;                             % s, first liftoff delay after a gait change
P.never = 1e9;                                % liftoff time meaning "no step planned"
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl.gait = Simulink.Bus.createMATLABStruct('GaitScheduleBus', [], [1 1], dd);
P.tpl.fh = Simulink.Bus.createMATLABStruct('FootholdPlanBus', [], [1 1], dd);
P.tpl.body = Simulink.Bus.createMATLABStruct('BodyRefBus', [], [1 1], dd);
P.tpl.ee = Simulink.Bus.createMATLABStruct('EeRefBus', [], [1 1], dd);
P.tpl.post = Simulink.Bus.createMATLABStruct('PostureRefBus', [], [1 1], dd);
P.q_stand = p.robot.q_stand(:);
P.n_mpc = size(P.tpl.body.x_ref, 2);
P.dt_mpc = 0.03;
end