function P = perceptionParams()
%PERCEPTIONPARAMS Parameters of the perception model (elevation map, G2).
p = defaultParams();
P.res = 0.05;                 % MAP_RES
P.n = 200;                    % MAP_N
P.lid_f = p.sensors.lid_f;
P.lid_r = p.sensors.lid_r;
P.self_box = [-0.50 0.52; -0.30 0.30; -0.65 0.35];   % base frame: points on the robot itself
P.z_min = -1.0; P.z_max = 2.5;                       % m above/below the base: keep
P.ring = [0.5 4.0];           % confidence ring around the robot (SCN-01, 0.5-4 m, decision log 2026-12-12)
P.down = sin(deg2rad(3));     % rays must point at least 3 deg down to count as top-surface points
P.band = 0.04;                % m, top band: points this close to the cell's top surface are averaged (2 sigma of range noise x 2)
P.rough_ok = 0.02;            % m, max height spread in 3x3 cells for a foothold
P.edge = 0.04;                % m, height step that counts as an edge
P.edge_margin = 2;            % cells kept away from an edge
dd = Simulink.data.dictionary.open('interfaces.sldd');
P.tpl.map = Simulink.Bus.createMATLABStruct('ElevationMapBus', [], [1 1], dd);
P.tpl.stairs = Simulink.Bus.createMATLABStruct('StairModelBus', [], [1 1], dd);
P.tpl.objects = Simulink.Bus.createMATLABStruct('ObjectPosesBus', [], [1 1], dd);
P.tpl.ball = Simulink.Bus.createMATLABStruct('BallStateBus', [], [1 1], dd);
end