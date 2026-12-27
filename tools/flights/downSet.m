function downSet(seeds, out, opts)
%DOWNSET Only the way down of the mission: backward down S17 with the cup, on the EKF.
%   downSet([8 4], folder) starts on the top landing with all feet clear of its edge (x = 3.0 m,
%   plus the seed's start error) and moves the saved runs to folder ('' = leave them).
%   opts.dx shifts the start (m): repeats of a borderline case with 1e-4 steps.
%   About 40 % of the time of a full mission (missionSet).
arguments
    seeds (1,:) double
    out (1,:) char = ''
    opts.dx (1,:) double = 0
    opts.StopTime (1,1) double = 40
end
for sd = seeds
    for dx = opts.dx
        t0 = tic;
        try
            cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = sd; scn = makeScenario(cfg);
            env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
            [run, r] = walkRun('CRAWL', 0.3, opts.StopTime, 'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W', ...
                'CupHeld', true, 'Seed', sd, 'StateSource', 'EKF', 'Start', [3.0 + dx 0 env.top(end) 0], ...
                'Name', sprintf('S17_down_W_EKF_dx%g_seed%d', 1e4 * dx, sd));
            s = metrics.stairRun(run, env); m = metrics.spillMargin(run); sh = metrics.shinContact(run, env, 'After', 3);
            x = squeeze(run.gt.state.p_feet(end, 1, :));
            fprintf('DOWN seed %2d dx %.1f mm | down %d fall %d (%.1f s) spill %d | margin %.2f | Must %d: nosing %.3f riser %.3f torque %.2f speed %.2f roll %.1f pitch %.1f limit %d | shin %.1f cm\n', ...
                sd, 1e3 * dx, all(x < env.x0(2)), r.fall, r.fallTime, r.spill, m.value, s.pass.must, s.minNosing, s.minRiser, s.torqueRatio, s.speedRatio, ...
                rad2deg(s.maxRoll), rad2deg(s.maxPitchErr), s.limitHits, 100 * sh.maxDepth);
        catch e
            fprintf('FLIGHT ERROR seed %d: %s\n', sd, getReport(e, 'extended', 'hyperlinks', 'off'));
        end
        clear run
        if ~isempty(out)
            d = dir(fullfile(projectRoot(), 'results', 'runs', '*down_W_EKF*.mat'));
            for k = 1:numel(d), movefile(fullfile(d(k).folder, d(k).name), out); end
        end
        Simulink.sdi.clear;
        fprintf('FLIGHT END seed %d after %.0f min\n', sd, toc(t0) / 60);
    end
end
end
