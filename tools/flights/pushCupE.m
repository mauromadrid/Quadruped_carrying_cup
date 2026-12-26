function pushCupE(tag, dirs, N, t0s, gait)
% CUP-09: walking on the flat with the cup, one 0.2 s push
for d = 1:size(dirs,1), for t0 = t0s, for F = N
    nx = 'BNF'; ny = 'RNL'; nm = sprintf('pushcupE_%s_%s_%s%s_t%d_%dN', gait, tag, nx(dirs(d,1)+2), ny(dirs(d,2)+2), round(100*t0), F);
    try
        [r, o] = walkRun(gait, 3, 7.5, 'Controller', 'W', 'Rebuild', 'off', 'CupHeld', true, 'StateSource', 'EKF', 'Seed', 1, 'Push', [t0 0.2 F*dirs(d,:) 0 0 0 0], 'Name', nm);
        s = r.gt.state; t = double(s.t(:)); q = double(s.q_WB); w = t > t0; roll = atan2d(2*(q(:,1).*q(:,2)+q(:,3).*q(:,4)), 1-2*(q(:,2).^2+q(:,3).^2));
        m = metrics.spillMargin(r); a = metrics.waiterError(r);
        fprintf('PC %-38s fell %d spill %d (t %.2f) end t %.2f | spill margin %.2f cup tilt %.1f deg | roll %.1f side %.2f m\n', nm, o.fall, o.spill, o.spillTime, t(end), m.value, rad2deg(a.max), max(abs(roll(w))), max(abs(s.p_WB(w,2))));
        if o.fall || o.spill, break, end
    catch e, fprintf('PC %s error: %s\n', nm, e.message); end
end, end, end
end
