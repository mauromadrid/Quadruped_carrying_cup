function s = ballEkfInit()
%BALLEKFINIT State of the ball EKF (ballEkf.m).
%#codegen
s.x = zeros(6, 1);
s.P = eye(6);
s.t_x = -1;            % time of s.x (capture time of the last detection used)
s.t_meas = -1;         % capture time of the last detection
s.z_last = zeros(3, 1);
s.n_meas = 0;          % detections since the last (re)start
s.n_bounces = 0;
s.t_hit = -1;          % capture time of the last modelled hit
s.pad = zeros(14, 12); % blade states, newest last (ballEkf paddleState)
s.spin = struct('buf', zeros(4, 45), 't0', 0, 'n', 0, 'near', false, 'w', zeros(3, 2));   % points of the flight (spinNet)
s.w = zeros(3, 2);     % spin before and after the bounce on the table, W
s.tab = false;         % this flight has bounced on the table
s.base = zeros(8, 12);  % base poses [t; p; q], newest last
end
