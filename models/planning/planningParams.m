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
P.trot.shift = 0;  P.trot.shift_rear = 0;  P.trot.rear_min = 0;     P.trot.tau_shift = 0.12;  P.trot.t_start = 0.04;  P.trot.shift_w = 7;   % same fields as crawl (codegen)
P.crawl.period = 1.8; P.crawl.duty = 1 - 0.28 / 1.8;   % 0.28 s swings, 0.17 s on four feet (was 3.2 s, 0.32 s swings: 0.09 m/s up S17, now 0.165;
                                              % 0.20 s swings spun the knees past their 14 rad/s, 1.2 s cycles put a shin into a step)
P.crawl.off = [0 0.5 0.25 0.75];             % RL -> FL -> RR -> FR
P.crawl.apex = 0.10;  P.crawl.vmax = 0.06;
P.crawl.shift = 0.8;                          % fraction of the way to the support-triangle centroid
P.crawl.shift_rear = 0.8;                     % the same for the swing of a rear foot
P.crawl.rear_min = 0;                         % m, swing of a front foot: centre of mass aimed at least this far in front of the line of the rear feet (0 = middle of the other three)
P.shift_horizon = true;                       % crawl: x_ref over the MPC horizon carries the coming body shifts
P.shift_rate = 100;                           % m/s, max speed of the crawl body shift (0.2 tried with accurate swing feet: still fell on S17)
P.shift_w = 14;                               % rad/s (> 0: on; the rate is per gait, G.shift_w), crawl body shift as a critically damped second-order motion whose speed
                                              % goes into the body reference (0 = low-pass with tau_shift and no speed: the body was braked while shifting)
P.shift_w_stop = 4;                           % rad/s, the same when the crawl has stopped: the body goes back to the middle over the four feet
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
P.dn_lead = 0.075;                           % m, trot down: the speed on the top landing is adjusted so the right leading foot leaves it with the tread this far ahead of its hip (0 = off)
P.dn_slow = 0.35;  P.dn_fast = 0.10;         % at most this share slower / faster for it
P.dn_floor = 0.28;                           % m, trot down: longest step from the last tread onto the floor (0 = off; knee over its 14 rad/s limit above 0.32)
P.m_land = 0.20;                             % m, trot down: feet on the top landing aimed this far from its edge (they land 7 to 9 cm past the aim)
P.ref_side = 0.03;                           % m, trot up: the reference stays within this of the body sideways (0 = off)
P.ref_lead_dn = 0;                           % m, trot down: reference at most this far ahead of the body along the flight (0 = off; 0.06 did not help, seed 2 fell)
P.ref_lead_up = 0.12;                       % m, trot up: reference at most this far ahead of the body along the flight (0 = off). Climbs without a push lag 5 to 7 cm; pushed ones got stuck while the path ran on up to 1 m
P.dn_reach = 0;                              % m, trot down: a leading foot's next tread at most this far behind its hip, else it stays (0 = off: at 0.15 the body ran over the waiting feet and tipped, 61 deg)
P.dn_change_t = 0.08;                       % s after liftoff, until when that decision can still change to waiting
P.dn_trail_v = 0.5;                        % s, more of it when pushed sideways, times the side speed above 0.1 m/s: a push also slows the body down (0 = off)
P.dn_trail = 0.08;                           % m, trot down: a trailing foot goes a tread down only if that lands it this far ahead of the measured body, else it waits one step (0 = off)
P.up_trail = 0.04;                           % m, trot up: a rear foot goes up a tread only if that lands it this far behind the measured body, else it waits one step (0 = off;
                                             % 16 passing EKF climbs: at least 6 cm behind, every climb that got stuck: 3 cm behind to 38 cm ahead)
P.aim_dn_back = 0.04;                        % m, trot down: leading feet aimed this much up the tread
P.trot_dn_spread = 99;                       % trot down: leading feet at most this many treads below the highest trailing foot
P.up_lead = 0.13;                            % m, trot up: the approach speed is adjusted so the rear right foot takes the first tread this far ahead of its hip (0 = off)
P.up_slow = 0.35;                            % at most this share slower for it
P.up_fast = 0.10;                            % at most this share faster
P.up_res = 0.05;                             % m, way kept in reserve when the touchdown is chosen: the body trails its plan by 5 to 8 cm
P.up_more = 0.04;                            % m, trot up: that first step may be this much longer than P.trot_up_max
P.up_ahead = 0.19;                           % m, trot up: a rear foot takes the first tread only when it lies at most this far ahead of its hip
P.m_land_up = 0.12;                          % m, trot up: feet aimed at least this far past the last edge
P.apex_first = 0.12;                         % m, trot up: swing height of the steps from the floor onto the stairs (the longest ones)
P.trot_up_max = 0.36;                        % m, trot on stairs: longest swing that goes up a tread (stride 0.28)
P.trot_st = P.trot;                          % trotting on stairs. 0.6 s cycles (0.30 s swings) rolled 30 deg about the
P.trot_st.period = 0.6;                      % diagonal support line and fell (S17 up nominal, seed 3). Same 0.25 s swings with
P.trot_st.duty = 1 - 0.25 / 0.6;             % 50 ms on four feet: a pair landing 30 ms late left none on the ground (seeds 6, 9);
                                             % 25 ms (0.55 s) fixed those but the nominal run and seed 1 stalled at the friction limit
P.crawl_cup_up = P.crawl;                    % climbing with the cup: between the old 3.2 s and the 1.8 s cycle (spilled, mission seed 0)
P.crawl_cup_up.period = 2.15;  P.crawl_cup_up.duty = 1 - 0.30 / 2.15;  P.crawl_cup_up.shift_w = 10;
P.crawl_cup = P.crawl;
P.crawl_cup.period = 3.6;  P.crawl_cup.duty = 1 - 0.50 / 3.6;  P.crawl_cup.shift_w = 7;
P.crawl_cup.shift_rear = 1;                  % with 0.8 the planned centre of mass was only 1 to 6 cm inside the triangle, the real one 0
P.crawl_cup.rear_min = 0.10;                 % 6 cm (the middle, front feet close to the rear ones) let the body tip backward when the front foot landed (EKF seed 20)
P.first_far = 0.05;                          % m, start of the crawl down: the rear right foot goes first if it stands this much further from the edge than the left one
P.hold_max = 2.0;                             % s, crawl down: a foot waits at most this long for the body to get over the other three (0 = off). With 0.5 the body was just turning back when the foot lifted (EKF seed 20)
P.hold_lead = 0.12;                           % s before the liftoff, when that is checked (the foot is still loaded)
P.hold_tc = 0.25;                             % s, body speed counted for this long: sqrt(height / g)
P.hold_margin = 0.01;                         % m inside the triangle. 100 steps on S17: -3 cm and less in the bad ones, 0 to 10 cm in the good ones
P.k_goal = 1.0;                               % 1/s, speed per metre to the goal
P.a_top = 0.4;                               % m/s^2, trot at the top of a climb: braking toward the goal
P.k_top = 3.0;                               % 1/s, and speed per metre over the last few cm
P.a_max = 0.5;                                % m/s^2
P.scan_yaw = deg2rad(20);                     % scan body-yaw sweep amplitude (coverage study)
P.scan_T = 5;                                 % s, its period
P.scan_ramp = 0.5;                            % s, fade in/out
P.yaw_rate_max = 0.4;                         % rad/s
P.z_rate = 0.15;                              % m/s, stand-up / height change
P.z_rate_trot = 0.45;                         % m/s, trotting on stairs (0.56 m/s on 31 deg stairs rises 0.34 m/s)
P.pitch_rate = 0.5;                           % rad/s, body pitch reference rate on stairs
P.pitch_rate_dn = 0.2;                        % rad/s, nose down on the way down with the cup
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
P.k_raib_trot = 0.12;                        % s, and for the trot with no stairs in sight: 0.2 fed a growing sway, 0.24 without the limit below made it worse
P.v_err_max = 0.15;                          % m/s, velocity error used for footholds at most
P.k_push = 0.22;                             % s, trot off the stairs, pushed: a foot lands this times the body's speed error at touchdown off its hip (0 = off)
P.s2s = 1;                                   % flat trot, sideways: share of the step-to-step law below (0 = off, 1 = fully; then k_push acts along the way only)
P.s2s_v = [0.7 1.1];                         % m/s, side speed up to which it acts fully, and from which not at all
P.tau_roll = 3;                              % s, mean roll it measures against
P.s2s_tau = [0.02 0.06 0.10 0.14 0.18 0.22]; % s before touchdown
% gains on [body beside the line of the standing feet (m), side speed (m/s), roll (rad), roll rate (rad/s)]: the state at touchdown
% predicted by a fit on 258 landings, times the LQR gain of the step-to-step model (238 steps), both from runs with M.k_arm = 1: fit again when the MPC changes
P.s2s_G = [0.0226 0.152 0.316 0.447 0.601 0.766; 0.132 0.164 0.140 0.194 0.242 0.296; -0.409 -0.288 -0.235 -0.166 -0.218 0.342; -0.0262 -0.0206 -0.0208 -0.0113 -0.0355 -0.0269];
P.s2s_nom = [-0.014 -0.005 0.004 0.012 0.021 0.030; -0.004 -0.010 -0.008 0.001 0 -0.006; 0.001 0.001 0.001 0.001 0.001 0.001; -0.007 -0.020 -0.005 0.025 -0.008 0.022];  % their values in undisturbed walking, FR + RL landing (mirrored for the others)
% the same for the trot backwards down the stairs (0.6 s cycle), fitted on 482 steps, 120 of them from runs with side pushes of 100 and 200 N:
% there the feet hardly answered the roll, 69 % of a sway was left after a step (30 % with the LQR gain, by the model)
P.s2s_dn = 0;                                % share of it: off, tried and rejected (decisions.md, 2026-12-24)
P.s2s_cap_dn = 0.12;                         % m, furthest from the usual place: a foot 19 cm further out stopped the body on the stairs
P.s2s_tau_dn = [0.02 0.07 0.12 0.17 0.22 0.27];
P.s2s_G_dn = [-0.0163 0.0937 0.191 0.00561 0.0547 0.379; 0.509 0.525 0.541 0.712 0.518 0.372; -0.14 0.0446 0.276 0.266 0.178 0.134; 0.00268 -0.026 -0.0232 0.0401 0.00056 -0.154; 0.521 0.326 -0.119 -0.682 -0.57 -0.0271; 0.334 0.366 0.358 0.0635 -0.338 -0.341];
P.s2s_nom_dn = [0.009 -0.0046 -0.018 -0.03 -0.042 -0.056; -0.019 -0.0036 0.002 -0.0034 -0.0018 0.012; 0.0006 0.0003 0.0031 0.0047 0.0032 0.0001; -0.025 0.032 -0.048 0.019 0.059 0.036; 0.016 0.014 0.019 0.013 0.015 0.011; -0.005 -0.025 0.025 0.065 0.035 -0.005];
P.v_push = [0.25 0.45];                      % m/s, speed error from which this acts, and from which it acts fully (normal walking: up to 0.20)
P.v_push_max = 1.2;                          % m/s, speed error used for it at most
P.reach_push = [0.30 0.30 0.06];             % m, furthest from the hip along and outward, and closest to the body's centre line
P.tau_z0 = 0.3;                              % s, no stairs in sight: the ground height follows the standing feet this fast
P.follow = [0.03 0.05];                      % m, rad: with controller L's policy walking, the body reference trails the body by this much
P.m_side = 0.05;                             % m, feet on the stairs stay this far inside the measured side edges, which jump by up to 4 cm (5 cm map cells): with 0.02 feet stepped off the side (0.08 with v_lat_max 1.0: 300 N from the left fell again)
P.push_travel = 0.38;                        % m, trot off the stairs: a swing moves its foot at most this far as seen from the body
P.ref_push = 0.08;                           % m, the reference stays within this of the pushed body
P.ref_edge = 0.4;                         % m, trot on the stairs: the path stays this far from their sides (0 = off)
P.ref_edge_v = 0.3;                        % m/s, how fast the path comes back when that limit moves in
P.ref_push_st = 0.12;                      % m, the same on the stairs, sideways only (0 = off)
P.k_lat = 0.20;                              % s, trot up stairs: sideways, a foot lands this times the side speed at touchdown off its hip (0 = off, as along the way)
P.a_lat = 11.4;                              % 1/s^2, side acceleration per metre off the line between the two standing feet (fit on 1000 trot steps)
P.v_lat_max = 0.6;                           % m/s, side speed used for that at most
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
P.cup = struct('home', A.carry.home, 'q_home', qh, 'k_pitch', A.carry.k_pitch, 'fwd_dn', 0.35, 'back_dn', 0.2, 'w_back', 2, 'w_th', 5, 'w', 5, 't_deploy', 2.5, 't_settle', 0.5, 'tau_d', 2, ...
    'dt', P.dt, 'g', p.g);                    % w rad/s, times s; fwd_dn m per rad of carry pitch, nose down; back_dn the same toward the body, nose up on the way down
% pick-up arm path (graspPlan.m, CUP-08): the cup is looked for where the
% mission plan says the pedestal is (prior), not where it really is
pm = p.mission.pedestal_area;
P.grasp = struct('n_try', 3, 't_check', 0.5, 't_fresh', 1.5, 'regrip', 0.05, 'prior', [mean(pm(1:2)); mean(pm(3:4)); p.pedestal.pose(3) + p.cup.grip_height], ...
    'd_look', 0.22, 'h_look', 0.16, 'wrist', p.sensors.wrist.xyz, 't_look', 2.5, ...
    'd_pre', 0.10, 'h_pre', 0.10, 't_pre', 2.0, 't_in', 1.5, 'closed', p.cup.grip_closed, ...
    't_close', 0.4, 'lift', 0.06, 't_lift', 1.5, 'home', A.carry.home, 't_move', 4.0, 'dt', P.dt);
P.grasp.any = false;                                       % only the cup counts as held
% the paddle from its stand (PICK_PADDLE): the same search, path and check; any load in the hand counts (the cup is on its pedestal)
P.graspPad = P.grasp; P.graspPad.any = true; P.graspPad.prior = p.paddle.stand(1:3)';
% put the cup back where it was picked up (placePlan.m)
P.place = struct('h_above', 0.08, 'gap', 0, 'tol', 0.015, 'd_back', 0.12, 'h_up', 0.10, 'open', 0.5, 't_open', 0.3, ...
    't_above', 4.0, 't_down', 2.5, 't_rest', 0.8, 't_back', 2.0, 't_up', 1.5, 'dt', P.dt);
P.keepup = struct('tcp_home', A.tcp_home, 'offset', A.offset', 'apex', 0.35, 'k_xy', 1.0, ...
    'tilt_max', deg2rad(20), 'v_max', 2.0, 'reach', 0.12, 't_min', 0.02);
% fun task L2 returns (returnPlan.m, strikeSolve.m)
P.table = p.table; P.table.z = p.table.h;     % top height, W
P.ret = struct('q_ready', A.swing.q_ready, 'tcp', A.tcp, 'offset', A.offset, ...
    'q_min', A.q_min + 0.03, 'q_max', A.q_max - 0.03, 'w_max', 0.85 * pi, ...   % rad/s, planned joint speed 1 in the cost
    'T_sw', 0.5, 'k_mg', 0.5, 'mg', 0.15, 'ik_iter', 20, ...                % penalty within mg rad of a joint limit
    'T', [0.65 0.8 0.95], 'ph', deg2rad([-90 -75 -60 -45 -30]), ...        % s, rad: return times and hand angles tried
    'x', [0.35 0.75], 'dx', 0.05, 'edge', 0.05, ...             % m, hit points: base-frame x range, spacing, clear of the table edge
    't_min', 0.05, 't_re', 0.15, 't_fix', 0.52, 'c_switch', 0.15, 'c_max', 1.05, 'c_drop', 1.5, 'sig_p', 0.05, 'land', 0.75, 'aim_in', 0.10, 'aim_net', 0.25, ...   % land: share of the table length
    'reach_y', [0.15 0.70; 0.40 0.62], 'reach_v', [5 7.5], ...  % m, ball lines beside the base (left +) returned without a shift, for slow and fast balls; m/s, along the table before the bounce (arm reach map 2026-12-28)
    'lean_max', 0.20, 'lean_far', 0.20, 'lean_w', 9, ...        % m, largest shift over the wide stance (0.10 over the normal one left 1 to 6 cm to tipping), a line this much farther is let go; its speed, rad/s
    'long', 0.06, ...                                         % m, and as much further to the front and back: without it the body shift left 7 cm of balance
    'wide', 0.16, 'st_ok', 0.03, 'st_again', 0.06, 'st_T', 2.0, 'spin', p.ball.spin_on, ...
    'back_max', 0.20, 'back_v', [5.6 6.4], ...                % m, body shift away from the table for fast balls; m/s, none below, full above (offline 17 instead of 11 of 22 balls above 6 m/s)
    'fore_max', 0.12, 'fore_v', [4.7 5.4], ...                % m, body shift toward the table for slow balls; m/s, full below, none above; 0.20 left 45 to 87 mm of balance ahead with the arm stretched and the robot fell (measured about 0.15 s after the launch: 0.4 m/s of drag)
    'step_max', 0.42, 'step_lean', 0.15, 'step_far', 0.08, 'step_v', [1.0 0.5], 'step_a', [3.0 1.0], 'step_t0', 9, 'step_hold', 0.25, 'sig_step', 0.03);   % side steps (returnSide), off with step_t0 9; trotting there: at 4 to 5 m/s the body still moved at the hit, 3 to 5 of 10 returned; m longest, m a line this much farther is let go, m/s and m/s^2 to the ball and back to the middle (back at 0.9 m/s the feet landed unevenly and the next ball tipped the robot), s to start and to stand still again before the hit (moving at 0.3 to 0.6 m/s the paddle was 3 to 13 cm off), s stay after the hit, m estimate this good   % m, feet this much further out at the table; stance reached, step again beyond; s, longest stepping
% one quick side step to a ball past the body shift: two swings of 0.2 s (returnSide). Off: 2 instead of 6 of 10 balls at +-0.75 m (docs/design/table-tennis-spin.md); on needs step_t0 0.05, step_max 0.20, step_lean 0.18
P.quick = struct('on', false, 'period', 0.4, 'gait', P.trot); P.quick.gait.period = 0.4; P.quick.gait.duty = 0.5;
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