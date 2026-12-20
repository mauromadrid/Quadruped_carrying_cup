classdef tPlantModel < matlab.unittest.TestCase
    %TPLANTMODEL G1 plant checks: the robot stands 10 s under joint PD, and
    %   NFR-01 (URDF inertials and limits, motor model) and NFR-02 (mass,
    %   CoM, standing torques vs gravityTorque within 2 %, joint signs vs
    %   rigidBodyTree). One 10 s simulation of models/plant/b2z1_plant.slx
    %   in an open-loop harness (tools/plant/plantHarness.m, standCmd.m).

    properties (Constant)
        StopTime = 10
    end

    properties
        Out
        Gt
        P
        Rb
        Idx
        Urdf
    end

    methods (TestClassSetup)
        function simulateStand(tc)
            tc.P = plantParams();
            tc.Rb = b2z1Tree('floating');
            [~, tc.Idx] = b2z1JointMap(tc.Rb);
            tc.Urdf = readUrdfLimits(fullfile(projectRoot(), 'robot', 'b2z1.urdf'));
            old = cd(projectRoot());          % mesh paths are relative to the root
            restore = onCleanup(@() cd(old));
            h = plantHarness(standCmd());
            tc.Out = sim(h, 'StopTime', num2str(tc.StopTime));
            tc.Gt = tc.Out.logsout.get('gt').Values;
            ti = tc.Out.SimulationMetadata.TimingInfo;
            fprintf('tPlantModel: %g s simulated in %.1f s, real-time factor %.2f\n', ...
                tc.StopTime, ti.ExecutionElapsedWallTime, tc.StopTime / ti.ExecutionElapsedWallTime);
        end
    end

    methods (Test)
        function standsTenSeconds(tc)
            g = tc.Gt;
            tc.verifyGreaterThanOrEqual(g.t.Data(end), tc.StopTime - 1e-6);
            z = g.state.p_WB.Data(:, 3);
            tc.verifyGreaterThan(min(z), tc.P.h0 - 0.03, 'Base sagged more than 3 cm');
            tc.verifyLessThan(max(z), tc.P.h0 + 0.01);
            rpy = quatToRpyLocal(g.state.q_WB.Data);
            tc.verifyLessThan(max(abs(rpy(:, 1:2)), [], 'all'), deg2rad(2), 'Roll/pitch above 2 deg');
            xy = g.state.p_WB.Data(:, 1:2);
            tc.verifyLessThan(max(vecnorm(xy - xy(1, :), 2, 2)), 0.03, 'Base drifted more than 3 cm');
            tc.verifyFalse(any(g.nonfoot_contact.Data), 'Trunk touched the ground');
            n = size(g.state.contact.Data, 1);
            late = g.state.contact.Data(round(n / 2):end, :);
            tc.verifyTrue(all(late, 'all'), 'A foot lost contact');
        end

        function realTimeFactorMeetsPlan(tc)
            % docs/design/milestones.md G1: at least 0.2.
            ti = tc.Out.SimulationMetadata.TimingInfo;
            tc.verifyGreaterThanOrEqual(tc.StopTime / ti.ExecutionElapsedWallTime, 0.2);
        end

        function environmentAndCupSwitchPerRun(tc)
            % RT (plantRun.m) changes terrain and cup without a rebuild.
            h = 'b2z1_plant_harness';
            in = Simulink.SimulationInput(h).setModelParameter('StopTime', '1');
            low = plantRun('FLAT');
            low.pos1(3) = low.pos1(3) - 0.05;
            cfg = defaultCfg(); cfg.env = 'S17';
            s17 = makeScenario(cfg);
            o = sim([in.setVariable('PLANT_RT', plantRun(s17, true), 'Workspace', h).setVariable('SCN', s17, 'Workspace', h), ...
                     in.setVariable('PLANT_RT', low, 'Workspace', h)], 'ShowProgress', 'off');
            m0 = urdfMass(tc.Rb);
            tc.verifyEqual(o(1).logsout.get('plant_mass').Values.Data(end), m0 + tc.P.cup.mass, 'RelTol', 1e-6);
            g = o(1).logsout.get('gt').Values;
            tc.verifyTrue(all(g.cup.active.Data));
            tc.verifyGreaterThan(min(g.cup.spill_margin_est.Data), 0);
            g = o(2).logsout.get('gt').Values;
            tc.verifyEqual(g.state.p_WB.Data(end, 3), tc.Gt.state.p_WB.Data(1001, 3) - 0.05, 'AbsTol', 0.01);
            tc.verifyFalse(any(g.cup.active.Data));
        end

        function scenarioReachesPlant(tc)
            % Start pose and payload of a randomised scenario (set R).
            h = 'b2z1_plant_harness';
            cfg = defaultCfg(); cfg.seed = 3; cfg.env = 'S17';
            scn = makeScenario(cfg);
            in = Simulink.SimulationInput(h).setModelParameter('StopTime', '0.5');
            o = sim(in.setVariable('SCN', scn, 'Workspace', h) ...
                .setVariable('PLANT_RT', plantRun(scn, true), 'Workspace', h));
            g = o.logsout.get('gt').Values;
            tc.verifyEqual(g.state.p_WB.Data(1, 1:2)', scn.start_pose(1:2), 'AbsTol', 1e-6);
            qw = g.state.q_WB.Data(1, :);
            tc.verifyEqual(2 * atan2(qw(4), qw(1)), scn.start_pose(4), 'AbsTol', 1e-6);
            tc.verifyEqual(o.logsout.get('plant_mass').Values.Data(end), ...
                urdfMass(tc.Rb) + tc.P.cup.mass * scn.payload_scale, 'RelTol', 1e-6);
        end

        function scenarioFrictionActs(tc)
            % Pushing the feet apart sideways: they grip at mu 0.9, slide at 0.05.
            h = 'b2z1_plant_harness';
            cmd = standCmd();
            cmd.q_des([1 7]) = cmd.q_des([1 7]) - 0.15;      % right hips out
            cmd.q_des([4 10]) = cmd.q_des([4 10]) + 0.15;    % left hips out
            mu = [0.9 0.05];
            spread = zeros(1, 2);
            for k = 1:2
                cfg = defaultCfg(); cfg.scenario.mu = mu(k);
                scn = makeScenario(cfg);
                in = Simulink.SimulationInput(h).setModelParameter('StopTime', '1');
                in = in.setVariable('CMD', cmd, 'Workspace', h).setVariable('SCN', scn, 'Workspace', h);
                o = sim(in.setVariable('PLANT_RT', plantRun(scn), 'Workspace', h));
                pf = o.logsout.get('gt').Values.state.p_feet.Data;    % 3 x 4 x N
                y = squeeze(pf(2, :, :));
                w = (y(2, :) + y(4, :) - y(1, :) - y(3, :)) / 2;
                spread(k) = w(end) - w(1);
            end
            tc.verifyLessThan(spread(1), 0.01);
            tc.verifyGreaterThan(spread(2), spread(1) + 0.02);
        end

        function scenarioMismatchStopsRun(tc)
            h = 'b2z1_plant_harness';
            cfg = defaultCfg(); cfg.scenario.mu = 0.4;
            in = Simulink.SimulationInput(h).setModelParameter('StopTime', '0.01');
            in = in.setVariable('PLANT_RT', plantRun(makeScenario(cfg)), 'Workspace', h);
            failed = false;
            try
                sim(in);
            catch
                failed = true;
            end
            tc.verifyTrue(failed, 'ScenarioBus and RT disagreed but the run continued');
        end

        function stopsAtFirstFall(tc)
            % No joint stiffness: the robot collapses. The run must end at
            % the fall time metrics.runOutcome reports, and run on if disabled.
            h = 'b2z1_plant_harness';
            cmd = standCmd();
            cmd.kp(:) = 0; cmd.tau_ff(:) = 0;
            in = Simulink.SimulationInput(h).setModelParameter('StopTime', '3') ...
                .setVariable('CMD', cmd, 'Workspace', h);
            o = sim(in);
            run = metrics.loadRun(o);
            r = metrics.runOutcome(run);
            tc.verifyTrue(r.fall);
            tc.verifyEqual(run.gt.t(end), r.fallTime, 'AbsTol', 2e-3);
            tc.verifyLessThan(run.gt.t(end), 3);
            o = sim(in.setVariable('PLANT_RT', plantRun('FLAT', false, false), 'Workspace', h) ...
                .setModelParameter('StopTime', num2str(r.fallTime + 0.05)));
            tc.verifyGreaterThan(o.logsout.get('gt').Values.t.Data(end), r.fallTime + 0.04);
        end

        function nfr01LimitsFromUrdf(tc)
            names = [b2z1JointMap(), {'jointGripper'}];
            for k = 1:numel(names)
                u = tc.Urdf.(names{k});
                tc.verifyEqual(tc.P.motor.tau_max(k), u.effort, 'RelTol', 1e-9, names{k});
                tc.verifyEqual(tc.P.motor.w_max(k), u.velocity, 'RelTol', 1e-3, names{k});
            end
            tc.verifyTrue(all(tc.P.motor.armature > 0) && all(tc.P.motor.b_visc > 0) && ...
                all(tc.P.motor.tau_coul > 0), 'Motor model needs armature and friction');
        end

        function nfr01SimscapeJointLimitsFromUrdf(tc)
            load_system('b2z1_plant');
            names = [b2z1JointMap(), {'jointGripper'}];
            for k = 1:numel(names)
                j = ['b2z1_plant/Mechanics/' names{k}];
                u = tc.Urdf.(names{k});
                tc.verifyEqual(str2double(get_param(j, 'LowerLimitBound')), u.lower, 'AbsTol', 1e-9, names{k});
                tc.verifyEqual(str2double(get_param(j, 'UpperLimitBound')), u.upper, 'AbsTol', 1e-9, names{k});
            end
        end

        function nfr01MotorModelSaturates(tc)
            P = tc.P;
            u = zeros(93, 1);
            u(1:18) = 1e4;                                      % huge feedforward
            [~, tm] = plantActuation(u, zeros(19, 1), zeros(19, 1), P);
            tc.verifyEqual(tm(1:18), P.motor.tau_max(1:18), 'AbsTol', 1e-9, 'Stall torque = URDF effort');
            qd = P.motor.w_max;                                 % motoring at w_max
            [~, tm] = plantActuation(u, zeros(19, 1), qd, P);
            frac = (P.motor.w_zero - 1) / (P.motor.w_zero - P.motor.knee);
            tc.verifyEqual(tm(1:18), frac * P.motor.tau_max(1:18), 'RelTol', 1e-9, 'Torque-speed curve');
            [~, tm] = plantActuation(u, zeros(19, 1), -qd, P); % braking: full torque
            tc.verifyEqual(tm(1:18), P.motor.tau_max(1:18), 'AbsTol', 1e-9);
            [tn, tm] = plantActuation(zeros(93, 1), zeros(19, 1), ones(19, 1), P);
            tc.verifyLessThan(tn, tm, 'Friction opposes motion');
        end

        function nfr02MassMatchesUrdf(tc)
            m = tc.Out.logsout.get('plant_mass').Values.Data(end);
            tc.verifyEqual(m, urdfMass(tc.Rb), 'RelTol', 1e-6);
        end

        function lidarsHaveTheirMassAtTheSensorFrames(tc)
            p = defaultParams(); q = homeConfiguration(tc.Rb); Tb = getTransform(tc.Rb, q, 'base_link');
            for s = {'lidar_front', 'lidar_rear'; p.sensors.lid_f, p.sensors.lid_r}
                T = Tb \ getTransform(tc.Rb, q, s{1}); d = s{2}.pitch_down;
                tc.verifyEqual(getBody(tc.Rb, s{1}).Mass, p.sensors.l2.mass, 'AbsTol', 1e-9, s{1});
                tc.verifyEqual(T(1:3, 4)', s{2}.xyz, 'AbsTol', 1e-6, s{1});
                tc.verifyEqual(T(1:3, 3)', [cos(s{2}.yaw) * cos(d), 0, -sin(d)], 'AbsTol', 1e-6, s{1});
            end
        end

        function nfr02ComMatchesRigidBodyTree(tc)
            [q, ~] = tc.stateAt(numel(tc.Gt.t.Data));
            c = centerOfMass(tc.Rb, q);
            tc.verifyEqual(tc.Gt.state.com_W.Data(end, :)', c, 'AbsTol', 1e-3);
        end

        function nfr02JointSignsMatchRigidBodyTree(tc)
            % Foot centres and the gripper frame from Simscape vs FK of the
            % rigidBodyTree at the simulated base pose and joint angles.
            feet = {'FR_foot', 'FL_foot', 'RR_foot', 'RL_foot'};
            for i = round(linspace(1, numel(tc.Gt.t.Data), 5))
                q = tc.stateAt(i);
                pf = tc.Gt.state.p_feet.Data(:, :, i);
                for f = 1:4
                    T = getTransform(tc.Rb, q, feet{f});
                    tc.verifyEqual(pf(:, f), T(1:3, 4), 'AbsTol', 1e-3, feet{f});
                end
                T = getTransform(tc.Rb, q, 'gripperStator');
                ptcp = T(1:3, 4) + T(1:3, 1:3) * tc.P.tcp_offset;
                tc.verifyEqual(tc.Gt.state.p_tcp.Data(i, :)', ptcp, 'AbsTol', 1e-3, 'TCP');
            end
        end

        function nfr02StandingTorquesMatchGravityTorque(tc)
            % Static stand: tau = G(q) - sum_i J_i' * w_i, with the simulated
            % contact forces applied at the sphere bottom (contact point).
            i = numel(tc.Gt.t.Data);
            q = tc.stateAt(i);
            F = tc.Gt.f_contact.Data(:, :, i);
            feet = {'FR_foot', 'FL_foot', 'RR_foot', 'RL_foot'};
            g = gravityTorque(tc.Rb, q);
            for f = 1:4
                J = geometricJacobian(tc.Rb, q, feet{f});   % [w; v]
                r = [0; 0; -tc.P.r_foot];
                g = g - J(4:6, :)' * F(:, f) - J(1:3, :)' * cross(r, F(:, f));
            end
            tauExp = g(tc.Idx - 1);                         % velocity indices
            tauSim = tc.Gt.tau_applied.Data(i, :)';
            % Friction at near-zero speed is part of the torque at the joint.
            qd = tc.Gt.state.qd.Data(i, :)';
            tauSim = tauSim - tc.P.motor.b_visc(1:18) .* qd - ...
                tc.P.motor.tau_coul(1:18) .* tanh(qd / tc.P.motor.w_coul);
            legs = 1:12;
            tol = 0.02 * max(abs(tauExp(legs)));
            tc.verifyEqual(tauSim(legs), tauExp(legs), 'AbsTol', tol, ...
                sprintf('Leg torques differ by more than 2 %% of the peak (%.2f N m)', tol));
            arm = 13:18;
            tc.verifyEqual(tauSim(arm), tauExp(arm), 'AbsTol', max(0.02 * max(abs(tauExp(arm))), 0.05));
        end
    end

    methods
        function [q, i] = stateAt(tc, i)
            g = tc.Gt.state;
            q = homeConfiguration(tc.Rb);
            q(1:4) = g.q_WB.Data(i, :)';
            q(5:7) = g.p_WB.Data(i, :)';
            q(tc.Idx) = g.q.Data(i, :)';
        end
    end
end

function L = readUrdfLimits(file)
doc = xmlread(file);
js = doc.getElementsByTagName('joint');
L = struct();
for i = 0:js.getLength() - 1
    j = js.item(i);
    lim = j.getElementsByTagName('limit');
    if lim.getLength() == 0, continue, end
    e = lim.item(0);
    L.(char(j.getAttribute('name'))) = struct( ...
        'effort', str2double(char(e.getAttribute('effort'))), ...
        'velocity', str2double(char(e.getAttribute('velocity'))), ...
        'lower', str2double(char(e.getAttribute('lower'))), ...
        'upper', str2double(char(e.getAttribute('upper'))));
end
end

function m = urdfMass(rb)
m = 0;
for k = 1:rb.NumBodies
    m = m + rb.Bodies{k}.Mass;
end
end

function rpy = quatToRpyLocal(q)
w = q(:, 1); x = q(:, 2); y = q(:, 3); z = q(:, 4);
roll = atan2(2 * (w .* x + y .* z), 1 - 2 * (x .^ 2 + y .^ 2));
pitch = asin(max(min(2 * (w .* y - z .* x), 1), -1));
yaw = atan2(2 * (w .* z + x .* y), 1 - 2 * (y .^ 2 + z .^ 2));
rpy = [roll pitch yaw];
end
