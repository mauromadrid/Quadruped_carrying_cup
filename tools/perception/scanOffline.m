function out = scanOffline(env, opts)
%SCANOFFLINE Run the lidars and the elevation map without the dynamics (robot standing).
%   out = scanOffline('S17') ray-casts opts.Seconds of 10 Hz lidar frames from
%   the stand pose (body yaw sweeping +-opts.YawAmp once per 5 s), feeds
%   them to perceptionStep and scores the final map with
%   metrics.scanCoverage (SCN-01/02), metrics.mapAccuracy (SCN-04) and the stair model with metrics.stairGeometry (SCN-05).
%   Fast check of the perception chain before a full simulation.
arguments
    env (1,:) char = 'FLAT'
    opts.Seconds (1,1) double = 5
    opts.YawAmp (1,1) double = deg2rad(20)
    opts.Seed (1,1) double = 0          % ScenarioBus seed: perturbed risers/treads and start pose (set R)
    opts.Start (1,:) double = []        % [x y z yaw] stand pose (z = ground under it), default from the scenario
end
p = defaultParams();
P = plantParams(env);
cfg = defaultCfg(); cfg.env = env; cfg.seed = opts.Seed;
if ~isempty(opts.Start), cfg.scenario.start_pose = opts.Start(:); end
scn = makeScenario(cfg);
P.env = envGeometry(env, P.env_n_max, scn.riser_dh(:), scn.tread_dd(:));
P.tab = [0, p.table.h];             % no table (plantLidarFrames)
yaw0 = scn.start_pose(4);
Pp = perceptionParams();
dd = Simulink.data.dictionary.open('interfaces.sldd');
g = Simulink.Bus.createMATLABStruct('GroundTruthBus', [], [1 1], dd);
est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
mis = stubData('MissionCmdBus');
mis.map_freeze = false;
pB = [reshape(scn.start_pose(1:2), 2, 1); scn.start_pose(3) + 0.546];
q = p.robot.q_stand(:);
s = perceptionInit(Pp.n);
clear perceptionStep                % its held stair model starts empty
armB = armChainFK(q, zeros(3, 1), eye(3));
nf = round(opts.Seconds * 10);
for fr = 0:nf - 1
    yaw = yaw0 + opts.YawAmp * sin(2 * pi * fr / 50);
    qW = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
    RB = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    arm = RB * armB + pB;
    g.state.p_WB = pB; g.state.q_WB = qW; g.state.q = q; g.state.p_tcp = arm(:, end);
    [lf, lr] = plantLidarFrames(g, fr, P);
    est.p_WB = pB; est.q_WB = qW;
    [map, stairs, ~, ~, s] = perceptionStep(s, lf, lr, est, mis, Pp);
end
out.map = map;
out.stairs = stairs;
out.state = s;
out.pB = pB;
out.stair = metrics.stairGeometry(stairs, P.env);
out.cov = metrics.scanCoverage(map, pB', P.env);
out.acc = metrics.mapAccuracy(map, pB', P.env);
fprintf('scanOffline %s, %g s, yaw +-%g deg: SCN-01 %.1f %%, SCN-02 %.1f %%, SCN-04 RMSE %.1f mm (%d cells), confidence %.2f\n', ...
    env, opts.Seconds, rad2deg(opts.YawAmp), 100 * out.cov.ring, 100 * out.cov.near, 1000 * out.acc.rmse, out.acc.n, map.confidence);
fprintf('  SCN-05: %d risers, max error riser %.1f / tread %.1f / nosing %.1f mm\n', out.stair.n, 1000 * out.stair.maxRiser, 1000 * out.stair.maxTread, 1000 * out.stair.maxNosing);
end