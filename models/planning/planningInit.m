function s = planningInit()
%PLANNINGINIT State of the planning model before its first step.
%#codegen
s.init = false;
s.gait = 0;              % 0 STAND, 1 TROT, 2 CRAWL
s.t0 = 0;                % gait clock start
s.p_ref = zeros(3, 1);
s.v_ref = zeros(3, 1);
s.yaw = 0;
s.yaw_rate = 0;
s.t_scan = 0;            % time in the scan sweep
s.scan_amp = 0;           % scan sweep amplitude, 0..1
s.shift = zeros(2, 1);   % crawl body shift, world-frame xy offset from p_ref
s.t_lo = 1e9 * ones(4, 1);
s.t_td = 1e9 * ones(4, 1);
end