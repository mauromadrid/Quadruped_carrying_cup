function [v, ok] = launchBall(speed, aim, p, side, w)
%LAUNCHBALL Launch velocity that brings a ball to an aim point after one bounce.
%   [v, ok] = launchBall(speed, aim): v (3x1, W axes) from the nozzle
%   params.launcher.p at the given speed, so that the ball clears the net,
%   bounces once on the near half and passes x0 + aim_x at the side and height
%   aim_yz + aim ([y; z], m). Of several elevations the lowest is taken (the
%   flattest ball). No elevation reaches the height exactly (a 6 m/s ball only
%   arrives between 0.94 and 1.02 m): the nearest one, ok = false if it is more
%   than 5 cm off. side: nozzle this far to the left of its place (m), the ball then
%   crosses the table at an angle. w: spin (3x1, rad/s, play frame): direction and
%   elevation then allow for the curve and the bounce, so that the ball still lands on
%   the near half. ok = false: no legal ball found. Used by plantRun and the offline studies.
arguments
    speed (1,1) double
    aim (2,1) double = [0; 0]
    p (1,1) struct = defaultParams()
    side (1,1) double = 0
    w (3,1) double = zeros(3, 1)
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
spin = B.spin_on > 0 && any(w ~= 0);
yaw = atan2(L.aim_yz(1) + aim(1) - L.p(2) - side, L.p(1) - L.aim_x);   % drag and bounce keep the ball in a vertical plane
v = speed * [-cos(a) * cos(yaw); cos(a) * sin(yaw); sin(a)];
if ~spin, return, end
yA = L.aim_yz(1) + aim(1); el = deg2rad(-25:60); ok = false;
for it = 1:6                                    % turn the nozzle until the curve ends at the aim point
    [yS, zS] = arriveSpin(el, yaw, speed, L.p(2) + side, w, G, L, B);
    [e, k] = min(abs(zS - zAim) + 0.5 * abs(yS - yA));
    if isnan(e), return, end                    % no legal ball at this speed and spin
    v = speed * [-cos(el(k)) * cos(yaw); cos(el(k)) * sin(yaw); sin(el(k))];
    ok = abs(yS(k) - yA) < 0.05;
    if abs(yS(k) - yA) < 0.01, return, end
    yaw = yaw + (yA - yS(k)) / (L.p(1) - L.aim_x);
end
end

function [yA, zA] = arriveSpin(el, yaw, speed, y0, w0, G, L, B)
% Side and height at the aim plane for balls with spin, one column per elevation; NaN
% without exactly one bounce on the near half (3 cm inside its edges).
n = numel(el); yA = nan(1, n); zA = yA; h = 0.005; m = 0.03;
for i = 1:n
    q = [L.p(1); y0; G.h + L.p(3)]; w = w0; nb = 0;
    v = speed * [-cos(el(i)) * cos(yaw); cos(el(i)) * sin(yaw); sin(el(i))];
    for k = 1:600
        a = [0; 0; -9.81] - B.kd * norm(v) * v + B.km * cross(w, v);
        q1 = q + h * v + 0.5 * h^2 * a; v1 = v + h * a;
        if q(1) > G.len / 2 && q1(1) <= G.len / 2 && q1(3) - B.r < G.h + G.net + 0.02, break, end
        if q1(3) < G.h + B.r && v1(3) < 0 && q1(1) > 0
            if nb > 0 || q1(1) > G.len / 2 - m || q1(1) < m || abs(q1(2)) > G.width / 2 - m, break, end
            nb = 1; q1(3) = G.h + B.r;
            [v1, w] = ballBounceSpin(v1, w, [0; 0; 1], zeros(3, 1), G.e, G.mu, G.grip, B.r);
        end
        if q1(1) <= L.aim_x
            if nb == 1, f = (q(1) - L.aim_x) / (q(1) - q1(1)); yA(i) = q(2) + f * (q1(2) - q(2)); zA(i) = q(3) + f * (q1(3) - q(3)); end
            break
        end
        q = q1; v = v1;
    end
end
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
        if B.spin_on > 0
            v1 = ballBounceSpin(v1, zeros(3, 1), [0; 0; 1], zeros(3, 1), G.e, G.mu, G.grip, B.r);
        else
            v1 = [G.e_t * v1(1); 0; -G.e * v1(3)];
        end
        [q1, v1] = ballFlight(q1, v1, (1 - f) * h, B.kd);
    end
    if q1(1) <= L.aim_x
        if nb == 1, f = (q(1) - L.aim_x) / (q(1) - q1(1)); z = q(3) + f * (q1(3) - q(3)); end
        return
    end
    q = q1; v = v1;
end
end
