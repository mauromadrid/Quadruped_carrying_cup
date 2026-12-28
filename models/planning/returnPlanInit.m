function s = returnPlanInit()
%RETURNPLANINIT State of returnPlan (table tennis returns).
%#codegen
s.on = false;              % a hit is planned
s.t_hit = -1;              % s, its time
s.xh = 0;                  % m, its x, W
s.T = 0;                   % s, flight time of the return
s.ph = 0;                  % rad, hand angle about the blade normal
s.r = struct('ok', false, 'q', zeros(6, 1), 'qd', zeros(6, 1), 'p', zeros(3, 1), 'R', eye(3), ...
    'twist', zeros(6, 1), 'n', [1; 0; 0], 'vpn', 0, 'v_out', zeros(3, 1), 'cost', inf);
end
