function s = plantSensors(t, q, qd, tau_motor, imu, fc, cup, P)
%PLANTSENSORS Build SensorBus from the Simscape measurements (ideal sensors;
%   noise and dropouts are added later from FaultBus / cfg.noise).
%   With P.noise_on (cfg.noise), sensorNoise adds IMU white noise and bias
%   random walk, encoder and foot-force noise, seeded by P.noise_seed.
%   imu = [Q_WI(4); a_W(3); w_W(3)] of imu_link, fc = foot contact forces
%   [3x4] flattened, FR FL RR RL, cup = [Q;p;v;w;a] of the cup frame (the cup
%   IMU sits on the gripper at the cup frame; its accelerometer gives the mean over each sample).
%#codegen
persistent n vc
s = P.sensor0;
s.t = t;
s.valid = true;
R = quatToR(imu(1:4));
s.imu_acc = R' * (imu(5:7) - [0; 0; -P.g]);     % specific force, IMU frame
s.imu_gyro = R' * imu(8:10);
s.q = q(1:18);
s.qd = qd(1:18);
s.tau_meas = tau_motor(1:18);
F = reshape(fc, 3, 4);
s.foot_force = sqrt(sum(F .^ 2, 1))';
s.gripper_q = -q(19);
s.holding = P.cup.held;
Rc = quatToR(cup(1:4));
% mean acceleration over the sample, as a real accelerometer with its anti-alias filter gives:
% single values every 2 ms aliased the jolts of the hand and hid the water's swing from cupStep
if isempty(vc), vc = cup(8:10) - P.dt_ctrl * cup(14:16); end
aC = (cup(8:10) - vc) / P.dt_ctrl;
vc = cup(8:10);
s.cup_imu_acc = Rc' * (aC - [0; 0; -P.g]);
s.cup_imu_gyro = Rc' * cup(11:13);
if P.noise_on
    if isempty(n)
        n = sensorNoiseInit(P.noise_seed, P.noise);
    end
    [s, n] = sensorNoise(s, n, P.noise, P.dt_ctrl);
end
end

function R = quatToR(qt)
w = qt(1); x = qt(2); y = qt(3); z = qt(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end
