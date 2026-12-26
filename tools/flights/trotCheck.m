function trotCheck(name)
% one-line summary of a trot stair run: fall, end x, speed, shins, tilt, height error, friction
f = dir(fullfile('results/runs', ['*' name '.mat'])); S = load(fullfile(f(end).folder, f(end).name)); run = S.run; s = run.gt.state;
sc0 = run.scenario; env = envGeometry('S17', 6, sc0.riser_dh(end, :)', sc0.tread_dd(end, :)'); x = s.p_WB(:,1);
q = s.q_WB; pitch = rad2deg(asin(max(-1, min(1, 2*(q(:,1).*q(:,3) - q(:,4).*q(:,2)))))); roll = rad2deg(atan2(2*(q(:,1).*q(:,2) + q(:,3).*q(:,4)), 1 - 2*(q(:,2).^2 + q(:,3).^2)));
i0 = find(x > 0.5, 1); i1 = find(x > 2.9, 1); sp = NaN; if ~isempty(i1), sp = 2.4 / (s.t(i1) - s.t(i0)); end
br = run.body_ref; zr = interp1(br.t, br.x_ref(:, 6), s.t, 'previous', 'extrap'); k = s.t > 1;
fall = abs(roll) > 30 | abs(pitch) > 50 | s.p_WB(:,3) < 0.2 + interp1([0 1 9], [0 0 0], 0); kf = find(abs(roll) > 30 | abs(pitch) > 50, 1);
sc = metrics.shinContact(run, env, 'After', 3); qd = max(abs(s.qd(:, 1:12)));
fprintf('%s: end x %.2f z %.2f | 0.5-2.9 m: %.3f m/s | first tip %s | max pitch %.1f roll %.1f | z below ref max %.3f | shins %.1f mm | knee max %s | fric=1 share %.2f\n', ...
    f(end).name, x(end), s.p_WB(end,3), sp, num2str(s.t(kf)), max(abs(pitch(k))), max(abs(roll(k))), max(zr(k) - s.p_WB(k,3)), 1000*sc.maxDepth, mat2str(qd(3:3:12), 3), mean(max(run.diag.friction_ratio, [], 2) > 0.99));

str = metrics.stairRun(run, env); fprintf('   STR must %d nosing %.3f riser %.3f torque %.2f speed %.2f limitHits %d swingHits %d %.2f s/riser, top landing %d\n', str.pass.must, str.minNosing, str.minRiser, str.torqueRatio, str.speedRatio, str.limitHits, str.swingHits, str.timePerRiser, x(end) > env.x0(end) && s.p_WB(end,3) > env.top(end) + 0.45);
end
