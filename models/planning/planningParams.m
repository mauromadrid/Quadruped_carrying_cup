function P = planningParams()
%PLANNINGPARAMS Parameters of the planning model (gait clock, footholds, body reference).
%   On stairs the crawl stride is one tread per cycle (planningStep).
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
P.trot.shift = 0;     P.trot.tau_shift = 0.12;  P.trot.t_start = 0.04;  P.trot.shift_w = 7;   % same fields as crawl (codegen)
P.crawl.period = 1.8; P.crawl.duty = 1 - 0.28 / 1.8;   % 0.28 s swings, 0.17 s on four feet (was 3.2 s, 0.32 s swings: 0.09 m/s up S17, now 0.165;
                                              % 0.20 s swings spun the knees past their 14 rad/s, 1.2 s cycles put a shin into a step)
P.crawl.off = [0 0.5 0.25 0.75];             % RL -> FL -> RR -> FR
P.crawl.apex = 0.10;  P.crawl.vmax = 0.06;
P.crawl.shift = 0.8;                          % fraction of the way to the support-triangle centroid
P.shift_horizon = true;                       % crawl: x_ref over the MPC horizon carries the coming body shifts
P.shift_rate = 100;                           % m/s, max speed of the crawl body shift (0.2 tried with accurate swing feet: still fell on S17)
P.shift_w = 14;                               % rad/s (> 0: on; the rate is per gait, G.shift_w), crawl body shift as a critically damped second-order motion whose speed
                                              % goes into the body reference (0 = low-pass with tau_shift and no speed: the body was braked while shifting)
P.crawl.tau_shift = 0.12;                     % s, low-pass of the body shift (world-frame offset from p_ref)
P.crawl.t_start = 0.5;                        % s, body shift before the first liftoff
P.crawl.shift_w = 14;                         % rad/s, the body shift fits in the 0.17 s on four feet (7 with the 3.2 s cycle)
% Carrying the cup down stairs: 0.50 s swings, 0.40 s on four feet. With 0.32 s the
% front feet dropped at 4.4 m/s going down the stairs, the reaction rolled the
% body at 2 rad/s and the cup spilled (arm joint 1 at its speed limit).
P.crawl_down = P.crawl;                      % going down stairs without the cup: the timing it was tuned with (2.6 s passed once,
P.crawl_down.period = 3.2;  P.crawl_down.duty = 0.9;  P.crawl_down.shift_w = 7;   % then fell in tStairsW; 2.2 s and 1.8 s rolled over at a rear foot)
P.trot_dn_hold = true;                       % trot down: standing feet hold their ground height in the body height goal
P.trot_leave_d = 0.10;                       % m, trot down: a trailing foot leaves the top landing once its foothold is this close to the edge
P.dn_leave = 0.24;                           % m, trot down: the leading feet leave the top landing right foot first, for a tread at most this far ahead of its hip (0 = off)
P.dn_floor = 0.28;                           % m, trot down: longest step from the last tread onto the floor (0 = off; knee over its 14 rad/s limit above 0.32)
P.m_land = 0.20;                             % m, trot down: feet on the top landing aimed this far from its edge (they land 7 to 9 cm past the aim)
P.ref_lead_dn = 0;                           % m, trot down: reference at most this far ahead of the body along the flight (0 = off; 0.06 did not help, seed 2 fell)
P.dn_reach = 0;                              % m, trot down: a leading foot's next tread at most this far behind its hip, else it stays (0 = off: at 0.15 the body ran over the waiting feet and tipped, 61 deg)
P.aim_dn_back = 0.04;                        % m, trot down: leading feet aimed this much up the tread
P.trot_dn_spread = 99;                       % trot down: leading feet at most this many treads below the highest trailing foot
P.trot_up_max = 0.36;                        % m, trot on stairs: longest swing that goes up a tread (stride 0.28)
P.trot_st = P.trot;                          % trotting on stairs. 0.6 s cycles (0.30 s swings) rolled 30 deg about the
P.trot_st.period = 0.6;                      % diagonal support line and fell (S17 up nominal, seed 3). Same 0.25 s swings with
P.trot_st.duty = 1 - 0.25 / 0.6;             % 50 ms on four feet: a pair landing 30 ms late left none on the ground (seeds 6, 9);
                                             % 25 ms (0.55 s) fixed those but the nominal run and seed 1 stalled at the friction limit
P.crawl_cup_up = P.crawl;                    % climbing with the cup: between the old 3.2 s and the 1.8 s cycle (spilled, mission seed 0)
P.crawl_cup_up.period = 2.4;  P.crawl_cup_up.duty = 1 - 0.30 / 2.4;  P.crawl_cup_up.shift_w = 10;
P.crawl_cup = P.crawl;
P.crawl_cup.period = 3.6;  P.crawl_cup.duty = 1 - 0.50 / 3.6;  P.crawl_cup.shift_w = 7;
P.k_goal = 1.0;                               % 1/s, speed per metre to the goal
P.a_max = 0.5;                                % m/s^2
P.scan_yaw = deg2rad(20);                     % scan body-yaw sweep amplitude (coverage study)
P.scan_T = 5;                                 % s, its period
P.scan_ramp = 0.5;                            % s, fade in/out
P.yaw_rate_max = 0.4;                         % rad/s
P.z_rate = 0.15;                              % m/s, stand-up / height change
P.z_rate_trot = 0.45;                         % m/s, trotting on stairs (0.56 m/s on 31 deg stairs rises 0.34 m/s)
P.pitch_rate = 0.5;                           % rad/s, body pitch reference rate on stairs
P.pitch_gain = 1.0;                           % body pitch = this share of the stair slope (0.75 fell on the first step)
P.pitch_over = deg2rad(3);                     % going down, the body tilts at most this much more than the stairs
P.fh_bias = 0.05;                             % m, foothold zone choice biased this far in the direction of travel
P.stair_reach = 0.6;                          % m, stair stride used from this far before the first riser to past the last
P.m_nosing = 0.07;                            % m, foothold centre past a nosing (STR-04 >= 4/6 cm + margin)
P.m_nosing_dn = 0.12;                        % m, nosing margin going down (feet land past the target)
P.leave_gap = 2;                               % crawl down: a rear foot leaves the top landing once both front feet stand this many steps below it
P.aim_short = 0.02;                           % m, crawl up: footholds this far short of the middle of the tread (feet land past the target)
P.h_climb = 0.01;                             % m, crawl up: body this much lower, keeps the knees bent with P.aim_short
P.h_back = 0.02;                              % m, body this much higher when walking down backward (shins clear of the step edges)
P.m_riser = 0.07;                             % m, foothold centre short of a riser face (STR-04 >= 2/3 cm + foot radius)
P.fh_one_tread = true;                        % crawl up stairs: each swing from a tread goes exactly one tread up
P.first_min = 0.15;                           % m, crawl up: no foothold on the bottom landing closer than this to the first riser
P.first_gap = 0.20;                           % m, crawl up: the last step before the stairs ends about this far from the first riser (0 = off)
P.rise_after_feet = true;                     % crawl up: the body rises for a front leg only once its foot steps up (else the knee straightens fully)
P.fh_crawl_ref = true;                        % crawl: footholds from the reference hips (not the swaying measured body)
P.fh_stairs_ref = false;                      % on stairs, foothold position along the flight from the reference body, not the swaying measured one
P.fh_hold_swing = false;                      % on stairs, hold each swing's foothold from its liftoff (no retarget across a riser)
P.fh_hold_tread = true;                       % crawl on stairs: a swing keeps the tread it started for
P.step_dz = 0.04;                             % m, footholds further apart in height than this are on different treads
P.guard = struct( ...                         % rejection of impossible stair models and footholds (stairGuard.m)
    'dz_foot', 0.06, ...                      % m, model against the height of a standing foot
    'edge', 0.05, ...                         % m, feet this close to a step edge are not compared
    'n_sig', 3, ...                           % interval half width in standard deviations of the measured step heights
    'dz_min', 0.04, ...                       % m, but at least this (few steps say little about the spread)
    'riser_max', 0.30);                       % m, foothold height change at most, until two steps are measured
P.k_raibert = 0.2;                           % s, velocity-error foothold gain
P.v_err_max = 0.15;                          % m/s, velocity error used for footholds at most
P.t_start = 0.04;                             % s, first liftoff delay after a gait change
P.never = 1e9;                                % liftoff time meaning "no step planned"
% fun task L1 keep-up (keepUpPlan.m): blade home and strike targets
A = armTaskParams();
P.ball = p.ball;
% cup path (cupPlan.m)
qh = [0; 1.45; -0.65; -0.8; 0; 0];             % carry posture: joints for the carry position, cup upright
for i = 1:50
    qh = armIkStep(qh, A.carry.home(:), eye(3), zeros(3, 1), zeros(3, 1), A.tcp, 2);
end
P.cup = struct('home', A.carry.home, 'q_home', qh, 'k_pitch', A.carry.k_pitch, 'fwd_dn', 0.35, 'w_th', 5, 'w', 5, 't_deploy', 2.5, 't_settle', 0.5, 'tau_d', 2, ...
    'dt', P.dt, 'g', p.g);                    % w rad/s, times s; fwd_dn m per rad of carry pitch, nose down
% pick-up arm path (graspPlan.m, CUP-08): the cup is looked for where the
% mission plan says the pedestal is (prior), not where it really is
pm = p.mission.pedestal_area;
P.grasp = struct('prior', [mean(pm(1:2)); mean(pm(3:4)); p.pedestal.pose(3) + p.cup.grip_height], ...
    'd_look', 0.22, 'h_look', 0.16, 'wrist', p.sensors.wrist.xyz, 't_look', 2.5, ...
    'd_pre', 0.10, 'h_pre', 0.02, 't_pre', 2.0, 't_in', 1.5, 'closed', p.cup.grip_closed, ...
    't_close', 0.4, 'lift', 0.06, 't_lift', 1.5, 'home', A.carry.home, 't_move', 4.0, 'dt', P.dt);
P.keepup = struct('tcp_home', A.tcp_home, 'offset', A.offset', 'apex', 0.35, 'k_xy', 1.0, ...
    'tilt_max', deg2rad(20), 'v_max', 2.0, 'reach', 0.12, 't_min', 0.02);
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl.gait = Simulink.Bus.createMATLABStruct('GaitScheduleBus', [], [1 1], dd);
P.tpl.fh = Simulink.Bus.createMATLABStruct('FootholdPlanBus', [], [1 1], dd);
P.tpl.body = Simulink.Bus.createMATLABStruct('BodyRefBus', [], [1 1], dd);
P.tpl.ee = Simulink.Bus.createMATLABStruct('EeRefBus', [], [1 1], dd);
P.tpl.post = Simulink.Bus.createMATLABStruct('PostureRefBus', [], [1 1], dd);
P.q_stand = p.robot.q_stand(:);
% arm held 3 deg off its joint2/joint3 stops (resting on them counted as limit hits, STR-07)
P.q_stand(14) = max(P.q_stand(14), 0.10);   % rad, folded arm held 6 deg off its stops: with the faster crawl it
P.q_stand(15) = min(P.q_stand(15), -0.10);  % shook into the 1 deg band of the limit at 0.05 (STR-07 limit hits)
P.n_mpc = size(P.tpl.body.x_ref, 2);
P.dt_mpc = 0.03;
end