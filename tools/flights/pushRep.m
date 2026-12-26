function pushRep(tag, up, seeds, F, shifts)
% one 0.2 s side push on the stairs (trot, EKF) per seed: side and moment alternate with the seed
for sd = seeds, for ks = shifts
  try
    cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = sd; sc = makeScenario(cfg); env = envGeometry('S17', 6, sc.riser_dh(:), sc.tread_dd(:));
    side = 1 - 2*mod(sd, 2); t0 = 3.6 + .1*mod(sd, 6); if up, t0 = t0 + .5; end, c = 'LR'; d = {'dn','up'};
    nm = sprintf('push%s_EKF_%s_%s_t%d_%dN_s%d_k%d', d{1+up}, tag, c(1+(side<0)), round(100*t0), F, sd, ks); a = {'Env','S17','Perception','REAL','Controller','W','StateSource','EKF','Seed',sd,'Rebuild','off','Push',[t0 .2 0 side*F 0 0 0 0],'Name',nm};
   
    if up, [r, o] = walkRun('TROT', 3.0, 9.5, 'Start', [ks*1e-4 0 0 0], a{:}); else, [r, o] = walkRun('TROT', 0.3, 11, 'Start', [3.2+ks*1e-4 0 1.02 0], 'GoalYaw', 0, a{:}); end
    s = r.gt.state; t = double(s.t(:)); q = double(s.q_WB); w = t > t0; ro = atan2d(2*(q(:,1).*q(:,2)+q(:,3).*q(:,4)), 1-2*(q(:,2).^2+q(:,3).^2));
    if up, x = squeeze(s.p_feet(end,1,:)); z = squeeze(s.p_feet(end,3,:)); ok = all(x > env.x0(end)) && all(z > env.top(end) - .02); else, ok = s.p_WB(end,1) < .6 && s.p_WB(end,3) < .65; end
    m = metrics.stairRun(r, env); sh = metrics.shinContact(r, env);
    fprintf('PU %-34s fell %d goal %d end t %.2f | roll %5.1f side %.2f m | STR must %d nosing %.3f riser %.3f torque %.2f limitHits %d shins %.1f mm\n', nm, o.fall, ok, t(end), max(abs(ro(w))), max(abs(s.p_WB(w,2))), m.pass.must, m.minNosing, m.minRiser, m.torqueRatio, m.limitHits, 1e3*sh.maxDepth);
  catch e, fprintf('PU seed %d error: %s\n', sd, e.message); end
end, end
end
