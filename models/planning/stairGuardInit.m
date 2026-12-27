function g = stairGuardInit()
%STAIRGUARDINIT State of stairGuard before its first stair model.
%   g.held has the fields, types and sizes of StairModelBus (tStairGuard checks it).
%#codegen
g.held = struct('t', 0, 'valid', false, 'detected', false, 'n_steps', int32(0), ...
    'direction', zeros(2, 1), 'riser_h', zeros(10, 1), 'tread_d', zeros(10, 1), ...
    'nosing', zeros(3, 2, 10), 'width', 0, 'landing_z', zeros(2, 1), 'confidence', 0);
g.n = 0;                  % steps of the model the interval comes from
g.mean = 0;               % m, mean step height
g.half = inf;             % m, half width of the interval
g.dz_max = inf;           % m, largest height change of one foothold (inf: P.guard.riser_max)
g.p_stood = zeros(3, 4);  % m, foot centres where each foot last had contact, W
g.stood = false(4, 1);    % it has had contact
g.rejected = 0;           % planner steps with a rejected model
end
