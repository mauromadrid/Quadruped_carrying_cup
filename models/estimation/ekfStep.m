function [x, est, d] = ekfStep(x, s, pose0, E)
%EKFSTEP One TS_CTRL step of the base state estimator (error-state EKF,
%   IMU + leg kinematics, after Bloesch et al. 2012).
%   x  filter state (ekfInit; x.init false before the first sample)
%   s  SensorBus; pose0 [x y z yaw] start pose (W); E estimationParams.
%   est RobotStateBus (source EKF); d diagnostics: d.nis [4x1] per-foot
%   normalised innovation, d.slip [4x1], d.contact [4x1].
%   Predict: strapdown IMU integration of p, v, C; feet as world points
%   with a contact-dependent random walk; biases as random walks.
%   Update: every foot's position relative to the IMU from encoders and
%   forward kinematics, y = fk(q) - C'(r - p), stacked (12 rows); a stance
%   foot whose innovation fails the chi2 gate is treated as slipping.
%   Error state [dp dv dth dr1..dr4 dba dbg] (27), attitude error dth in W:
%   C = Exp(dth) * Chat.
%#codegen
d.nis = zeros(4, 1);
d.slip = false(4, 1);
d.contact = false(4, 1);
if ~x.init
    % Start once the robot stands still on four loaded feet for E.n_quiet
    % samples: the first plant samples are zeros and the drop onto the
    % ground shakes the IMU (roll and pitch come from the accelerometer).
    quiet = abs(norm(s.imu_acc) - E.g) < E.quiet_acc && norm(s.imu_gyro) < E.quiet_gyro ...
        && all(s.foot_force > E.f_on) && norm(s.q) > 0.1;
    if quiet
        x.quiet = x.quiet + 1;
    else
        x.quiet = 0;
    end
    if all(s.foot_force > E.f_on)
        x.loaded = x.loaded + 1;
    end
    if x.quiet >= E.n_quiet
        x = ekfInit(s, pose0, E, false);
    elseif x.loaded >= E.n_loaded
        % walking from the start: never quiet; take the start as level
        x = ekfInit(s, pose0, E, true);
    end
else
    x = ekfPredict(x, s, E);
    x = ekfContact(x, s, E);
    [x, d] = ekfUpdateLegs(x, s, E, d);
end
d.contact = x.contact;
if x.init
    est = ekfOutput(x, s, E);
else
    % Before the filter starts the controller still needs a state: the start
    % pose, level, at the height leg kinematics give (no velocity).
    est = ekfOutput(ekfInit(s, pose0, E, true), s, E);
end
end

