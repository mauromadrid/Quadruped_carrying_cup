function roughCup(tag, gaits, cup, src, seed, T)
% walking blind over the boards of ROUGH, with the cup held by the arm
if nargin < 4, src = 'GT'; end, if nargin < 5, seed = 0; end, if nargin < 6, T = 25; end
for g = 1:numel(gaits), Tg = T; if strcmp(gaits{g}, 'TROT'), Tg = 13; end
    nm = sprintf('rough_%s_%s_%s_cup%d_s%d', src, gaits{g}, tag, cup, seed);
    try
        [r, o] = walkRun(gaits{g}, 4.0, Tg, 'Env', 'ROUGH', 'Controller', 'W', 'Rebuild', 'off', 'CupHeld', cup, 'StateSource', src, 'Seed', seed, 'Name', nm);
        s = r.gt.state; t = double(s.t(:)); q = double(s.q_WB); w = t > 1; roll = atan2d(2*(q(:,1).*q(:,2)+q(:,3).*q(:,4)), 1-2*(q(:,2).^2+q(:,3).^2)); pit = asind(2*(q(:,1).*q(:,3)-q(:,4).*q(:,2)));
        ex = ''; if cup, m = metrics.spillMargin(r); a = metrics.waiterError(r); c = metrics.cupTracking(r); ex = sprintf('spill %d margin %.2f cup tilt rms %.1f max %.1f deg pos %.0f mm', o.spill, m.value, rad2deg(a.rms), rad2deg(a.max), 1e3*c.rms); end
        fprintf('RG %-30s fell %d %s end t %.1f x %.2f | roll %.1f pitch %.1f | highest ground under a foot %.0f mm | %s\n', nm, o.fall, o.fallCause, t(end), s.p_WB(end,1), max(abs(roll(w))), max(abs(pit(w))), 1e3*max(double(r.gt.terrain_h_feet(:))), ex);
    catch e, fprintf('RG %s error: %s\n', nm, e.message); end
end
end
