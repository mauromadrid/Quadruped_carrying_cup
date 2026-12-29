function s = planningInit()
%PLANNINGINIT State of the planning model before its first step.
%#codegen
s.init = false;
s.gait = 0;              % 0 STAND, 1 TROT, 2 CRAWL
s.t0 = 0;                % gait clock start
s.ph = 0;                % phase added to all feet: 0.5 starts the crawl with the rear right foot instead of the rear left one
s.t_held = 0;            % s, how long the next foot of the crawl has waited for the body
s.slow = false;          % crawl with the slower swings (cup going down stairs)
s.p_ref = zeros(3, 1);
s.v_ref = zeros(3, 1);
s.yaw = 0;
s.yaw_rate = 0;
s.edge_lo = inf; s.edge_hi = -inf;   % sides of the stairs, the widest seen so far
s.edge_w = 0;                        % where the path was across them in the last step
s.roll_lp = 0;            % slow mean of the body roll (rad)
s.z0 = 0;                 % flat ground height (feet at the start)
s.z_td = zeros(1, 4);      % ground height of each leg's planned touchdown
s.p_td = zeros(3, 4);       % planned touchdown, held during a swing on stairs
s.dn_stay = false(4, 1);    % trot on stairs: a trailing foot waits on its tread this step
s.dn_down = false(4, 1);    % its foothold was on the next tread one planner step ago
s.td_held = false(4, 1);    % p_td(:, i) is held for the current swing
s.lo_xy = zeros(2, 4);      % where each foot stood before its swing
s.lo_rel = zeros(2, 4);     % the same, seen from the body
s.lo_z = zeros(1, 4);       % its height there (foot centre)
s.guard = stairGuardInit(); % last good stair model and the step heights measured so far
s.t_up = 0;              % trot up: touchdown time of the rear right foot's first step onto the stairs (0 = not chosen)
s.t_leave = 0;           % trot down: touchdown time of the rear right foot's first step off the top landing (0 = not chosen)
s.pitch = 0;              % body pitch reference, positive nose up (stairs)
s.t_scan = 0;            % time in the scan sweep
s.scan_amp = 0;           % scan sweep amplitude, 0..1
s.shift_v = zeros(2, 1); % its speed (P.shift_w > 0)
s.fore = struct('goal', 0, 'on', false);   % body shift toward the table (returnFore)
s.lean = 0;              % m, sideways body shift for a returned ball (returnLean)
s.shift = zeros(2, 1);   % crawl body shift, world-frame xy offset from p_ref
s.t_lo = 1e9 * ones(4, 1);
s.t_td = 1e9 * ones(4, 1);
s.cup = cupPlanInit();    % cup path (cupPlan)
s.spot = zeros(3, 1);     % where the cup was picked up: [x y] W, height above the feet (placePlan)
s.place = placePlanInit(); % putting it back
s.grasp = graspPlanInit(); % pick-up arm path (graspPlan)
s.side = struct('goal', 0, 't_hit', 0, 'step', false, 'at', 0);   % side steps to a ball (returnSide)
s.st = struct('on', false, 't0', -10);   % steps to the wide stance at the table (readyStance)
s.ret = returnPlanInit();  % table tennis returns (returnPlan)
end