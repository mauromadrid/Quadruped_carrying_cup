function R = missionReport(run, seed)
%MISSIONREPORT Requirements of one mission run, task by task, printed as a short table.
%   R = missionReport(run, seed): run from missionRun or openRun (with modes as
%   MissionMode or int32). Climb and descent are cut out with metrics.sliceRun
%   and judged by metrics.stairRun on the seed's true stairs.
arguments
    run (1,1) struct
    seed (1,1) double = 0
end
stubData('MissionCmdBus');                              % defines MissionMode
cfg = defaultCfg(); cfg.env = 'S17'; cfg.seed = seed;
scn = makeScenario(cfg);
env = envGeometry('S17', 6, scn.riser_dh(:), scn.tread_dd(:));
run.mission.mode = MissionMode(run.mission.mode);
R.scan = metrics.scanStill(run);
R.switches = metrics.modeSwitches(run);
w = R.switches;
for i = 1:numel(w.t)
    fprintf('  %6.2f s  %-17s -> %-17s torque jump %4.1f %% (before %4.1f %%)  dv %.3f m/s\n', w.t(i), ...
        char(MissionMode(w.from(i))), char(MissionMode(w.to(i))), 100 * w.jump(i), 100 * w.before(i), w.dv(i));
end
fprintf('  scan %.1f s slip %.1f mm drift %.1f mm | done at %.1f s | MIS-02 %d MIS-03 %d\n', ...
    R.scan.tScan, 1e3 * R.scan.slip, 1e3 * R.scan.drift, w.tDone, w.pass.mis02, w.pass.mis03);
ends = [w.t(:); run.mission.t(end)];
fprintf('  lowest spill margin per task:');
for i = 1:numel(w.t)
    m = metrics.spillMargin(metrics.sliceRun(run, ends(i), ends(i + 1)));
    if ~isnan(m.value), fprintf(' %s %.2f at %.1f s,', char(MissionMode(w.to(i))), m.value, m.tMaxRise); end
end
fprintf('\n');
names = {'CLIMB', 'DESCEND'};
for n = 1:2
    in = run.mission.t(run.mission.mode == MissionMode.(names{n}));
    if isempty(in), continue, end
    part = metrics.sliceRun(run, in(1), in(end));
    s = metrics.stairRun(part, env); m = metrics.spillMargin(part); e = metrics.waiterError(part);
    R.(names{n}) = struct('stairs', s, 'margin', m.value, 'waiter', e);
    fprintf('  %-7s %5.1f s | margin %.2f | cup %.1f/%.1f deg | Must %d: nosing %.3f riser %.3f torque %.2f speed %.2f roll %.1f pitch %.1f limit %d | %.2f s/riser\n', ...
        names{n}, in(end) - in(1), m.value, rad2deg(e.rms), rad2deg(e.max), s.pass.must, s.minNosing, s.minRiser, ...
        s.torqueRatio, s.speedRatio, rad2deg(s.maxRoll), rad2deg(s.maxPitchErr), s.limitHits, s.timePerRiser);
end
end
