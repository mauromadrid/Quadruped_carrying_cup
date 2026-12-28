function [v, ok] = launchBall(speed, aim, p)
%LAUNCHBALL Launch velocity that brings a ball to an aim point after one bounce.
%   [v, ok] = launchBall(speed, aim): v (3x1, W axes) from the nozzle
%   params.launcher.p at the given speed, so that the ball clears the net,
%   bounces once on the near half and passes x0 + aim_x at the side and height
%   aim_yz + aim ([y; z], m). Of several elevations the lowest is taken (the
%   flattest ball). No elevation reaches the height exactly (a 6 m/s ball only
%   arrives between 0.94 and 1.02 m): the nearest one, ok = false if it is more
%   than 5 cm off. Used by plantRun (the plant) and the offline studies.
arguments
    speed (1,1) double
    aim (2,1) double = [0; 0]
    p (1,1) struct = defaultParams()
end
G = p.table; L = p.launcher; B = p.ball;
zAim = L.aim_yz(2) + aim(2);
el = deg2rad(-25:0.5:60);
zA = nan(size(el));
for i = 1:numel(el), zA(i) = arrive(el(i), speed, G, L, B); end
i = find(diff(sign(zA - zAim)) ~= 0 & ~isnan(zA(1:end - 1)) & ~isnan(zA(2:end)), 1);
if isempty(i)
    [e, k] = min(abs(zA - zAim));
    a = el(k); ok = e < 0.05;
else
    a = el(i) + (zAim - zA(i)) / (zA(i + 1) - zA(i)) * (el(i + 1) - el(i)); ok = true;
end
yaw = atan2(L.aim_yz(1) + aim(1) - L.p(2), L.p(1) - L.aim_x);   % drag and bounce keep the ball in a vertical plane
v = speed * [-cos(a) * cos(yaw); cos(a) * sin(yaw); sin(a)];
end

function z = arrive(a, speed, G, L, B)
% Height (above the ground) at the aim plane after exactly one legal bounce, NaN otherwise.
q = [L.p(1); 0; G.h + L.p(3)]; v = speed * [-cos(a); 0; sin(a)];
z = NaN; nb = 0; h = 0.005;
for k = 1:600
    [q1, v1] = ballFlight(q, v, h, B.kd);
    if q(1) > G.len / 2 && q1(1) <= G.len / 2 && q1(3) - B.r < G.h + G.net + 0.02, return, end
    if q1(3) < G.h + B.r && q1(1) > 0 && v1(3) < 0
        if q1(1) > G.len / 2 || nb > 0, return, end
        nb = 1;
        f = (q(3) - G.h - B.r) / (q(3) - q1(3));
        [q1, v1] = ballFlight(q, v, f * h, B.kd);
        v1 = [G.e_t * v1(1); 0; -G.e * v1(3)];
        [q1, v1] = ballFlight(q1, v1, (1 - f) * h, B.kd);
    end
    if q1(1) <= L.aim_x
        if nb == 1, f = (q(1) - L.aim_x) / (q(1) - q1(1)); z = q(3) + f * (q1(3) - q(3)); end
        return
    end
    q = q1; v = v1;
end
end
