function s = planningInit()
%PLANNINGINIT State of the planning model before its first step.
%#codegen
s.init = false;
s.gait = 0;              % 0 STAND, 1 TROT, 2 CRAWL
s.t0 = 0;                % gait clock start
s.slow = false;          % crawl with the slower swings (cup going down stairs)
s.p_ref = zeros(3, 1);
s.v_ref = zeros(3, 1);
s.yaw = 0;
s.yaw_rate = 0;
s.z0 = 0;                 % flat ground height (feet at the start)
s.z_td = zeros(1, 4);      % ground height of each leg's planned touchdown
s.p_td = zeros(3, 4);       % planned touchdown, held during a swing on stairs
s.td_held = false(4, 1);    % p_td(:, i) is held for the current swing
s.lo_xy = zeros(2, 4);      % where each foot stood before its swing
s.lo_z = zeros(1, 4);       % its height there (foot centre)
s.guard = stairGuardInit(); % last good stair model and the step heights measured so far
s.pitch = 0;              % body pitch reference, positive nose up (stairs)
s.t_scan = 0;            % time in the scan sweep
s.scan_amp = 0;           % scan sweep amplitude, 0..1
s.shift_v = zeros(2, 1); % its speed (P.shift_w > 0)
s.shift = zeros(2, 1);   % crawl body shift, world-frame xy offset from p_ref
s.t_lo = 1e9 * ones(4, 1);
s.t_td = 1e9 * ones(4, 1);
s.cup = cupPlanInit();    % cup path (cupPlan)
s.grasp = graspPlanInit(); % pick-up arm path (graspPlan)
end