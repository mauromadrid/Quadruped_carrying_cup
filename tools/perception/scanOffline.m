function out = scanOffline(env, opts)
%SCANOFFLINE Run the lidars and the elevation map without the dynamics (robot standing).
%   out = scanOffline('S17') ray-casts opts.Seconds of 10 Hz lidar frames from
%   the stand pose (body yaw sweeping +-opts.YawAmp once per 5 s), feeds
%   them to perceptionStep and scores the final map with
%   metrics.scanCoverage (SCN-01/02) and metrics.mapAccuracy (SCN-04).
%   Fast check of the perception chain before a full simulation.
arguments
    env (1,:) char = 'FLAT'
    opts.Seconds (1,1) double = 5
    opts.YawAmp (1,1) double = deg2rad(20)
end
p = defaultParams();
P = plantParams(env);
Pp = perceptionParams();
dd = Simulink.data.dictionary.open('interfaces.sldd');
g = Simulink.Bus.createMATLABStruct('GroundTruthBus', [], [1 1], dd);
est = Simulink.Bus.createMATLABStruct('RobotStateBus', [], [1 1], dd);
mis = stubData('MissionCmdBus');
mis.map_freeze = false;
pB = [0; 0; 0.546];
q = p.robot.q_stand(:);
s = perceptionInit(Pp.n);
armB = armChainFK(q, zeros(3, 1), eye(3));
nf = round(opts.Seconds * 10);
for fr = 0:nf - 1
    yaw = opts.YawAmp * sin(2 * pi * fr / 50);
    qW = [cos(yaw / 2); 0; 0; sin(yaw / 2)];
    RB = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    arm = RB * armB + pB;
    g.state.p_WB = pB; g.state.q_WB = qW; g.state.q = q; g.state.p_tcp = arm(:, end);
    [lf, lr] = plantLidarFrames(g, fr, P);
    est.p_WB = pB; est.q_WB = qW;
    [map, ~, ~, ~, s] = perceptionStep(s, lf, lr, est, mis, Pp);
end
out.map = map;
out.cov = metrics.scanCoverage(map, pB', P.env);
out.acc = metrics.mapAccuracy(map, pB', P.env);
fprintf('scanOffline %s, %g s, yaw +-%g deg: SCN-01 %.1f %%, SCN-02 %.1f %%, SCN-04 RMSE %.1f mm (%d cells), confidence %.2f\n', ...
    env, opts.Seconds, rad2deg(opts.YawAmp), 100 * out.cov.ring, 100 * out.cov.near, 1000 * out.acc.rmse, out.acc.n, map.confidence);
end