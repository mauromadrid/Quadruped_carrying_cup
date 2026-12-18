function o = cupInit()
%CUPINIT State of the cup observer (cupStep.m).
%   psi, s: slosh state as in plantSlosh (surface tilt about cup x, y
%   relative to the cup, rad; inertial surface rate, rad/s); f, w: last cup
%   IMU sample (specific force, rate); init: pendulum started.
%#codegen
o.init = false;
o.psi = zeros(2, 1);
o.s = zeros(2, 1);
o.f = zeros(3, 1);
o.w = zeros(3, 1);
end