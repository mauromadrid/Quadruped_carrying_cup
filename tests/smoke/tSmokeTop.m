classdef tSmokeTop < matlab.unittest.TestCase
    % Smoke suite: b2z1_top runs end to end and logs every contract signal.
    % G0: one run on stubs. Later gates add one set-N run per task here
    % (NFR-06: whole smoke suite <= 30 min).

    properties (Constant)
        LogNames = {'scenario', 'cmd', 'gt', 'est', 'cup_est', 'stairs', 'objects', 'table_fix', ...
            'ball', 'mission', 'gait', 'footholds', 'ee_ref', 'diag', ...
            'body_ref', 'posture_ref', 'ball_det', ...
            'sensors'};   % SensorBus at full rate, for estimator replays (decisions.md 2026-12-17)
    end

    methods (Test)
        function topRunsOnStubs(tc)
            cfg = defaultCfg();
            cfg.stopTime = 0.5;
            out = sim(makeSimInput(cfg));
            tc.assertEmpty(out.ErrorMessage);
            names = out.logsout.getElementNames();
            tc.verifyEqual(sort(names(:)).', sort(tSmokeTop.LogNames));

            run = metrics.loadRun(out);
            tc.verifyEqual(run.gt.t(end), 0.5, 'AbsTol', 1e-9);
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            ts = getValue(getEntry(getSection(dd, 'Design Data'), 'TS_CTRL'));
            if isa(ts, 'Simulink.Parameter'), ts = ts.Value; end
            n = round(0.5 / ts);
            tc.verifyEqual(numel(run.gt.t), n + 1);          % TS_CTRL
            tc.verifyEqual(numel(run.est.t), floor(n / 5) + 1); % TS_CTRL decimated by 5 (portSpec)
            tc.verifyEqual(numel(run.mission.t), 26);        % 50 Hz
            tc.verifyTrue(all(run.est.valid));
            tc.verifyTrue(allFinite(run), 'NaN or Inf on a logged bus');

            r = metrics.runOutcome(run);
            tc.verifyTrue(r.success, 'Stub robot should stand without falling');

            % the saved file holds every log and every plot can be drawn from it
            tmp = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            file = saveRun(run, r, cfg, 'smoke', 'Folder', tmp);
            tc.verifyEqual(sort(fieldnames(openRun(file)))', sort(tSmokeTop.LogNames));
            figs = plotRun(file, 'Visible', false);
            tc.addTeardown(@() close(figs));
            tc.verifyGreaterThanOrEqual(numel(figs), 8);
        end

        function topStandsOnRealPlant(tc)
            % Simscape plant in the top model, joint PD from the control stub.
            cfg = defaultCfg();
            cfg.plant = 'SIM';
            cfg.stopTime = 2;
            out = sim(makeSimInput(cfg));
            tc.assertEmpty(out.ErrorMessage);
            run = metrics.loadRun(out);
            r = metrics.runOutcome(run);
            tc.verifyTrue(r.success, 'Robot should stand without falling');
            ti = out.SimulationMetadata.TimingInfo;
            rtf = cfg.stopTime / ti.ExecutionElapsedWallTime;
            fprintf('tSmokeTop: top model with real plant, real-time factor %.2f\n', rtf);
            tc.verifyGreaterThanOrEqual(rtf, 0.2);
        end

        function everyVariantChoiceCompiles(tc)
            % Each non-default choice must at least compile (placeholders included).
            S = portSpec();
            map = struct('TestInputs', 'testInputs', 'Plant', 'plant', ...
                'StateSource', 'stateSource', 'Perception', 'perception', ...
                'Mission', 'mission', 'Planning', 'planning', ...
                'RLResidual', 'rl', 'Control', 'controller');
            for k = 1:numel(S.slots)
                slot = S.slots(k);
                for c = 2:size(slot.choices, 1)
                    cfg = defaultCfg();
                    cfg.(map.(slot.name)) = slot.choices{c, 1};
                    cfg.stopTime = 0.01;
                    out = sim(makeSimInput(cfg));
                    tc.verifyEmpty(out.ErrorMessage, sprintf('%s = %s', slot.name, slot.choices{c, 1}));
                end
            end
        end
    end
end

function ok = allFinite(s)
ok = true;
f = fieldnames(s);
for k = 1:numel(f)
    v = s.(f{k});
    if isstruct(v)
        ok = ok && allFinite(v);
    elseif isnumeric(v) && isfloat(v)
        ok = ok && all(isfinite(v(:)));
    end
end
end
