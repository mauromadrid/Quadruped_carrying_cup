function n = sensorNoiseInit(seed, N)
%SENSORNOISEINIT Noise state for sensorNoise.m from a seed (any integer).
%   The turn-on biases are drawn from the same generator, so the seed fixes
%   them too: n.ba (m/s^2) and n.bg (rad/s), IMU frame.
%#codegen
x = uint32(mod(double(seed) * 2654435761 + 12345, 4294967296));
if x == 0
    x = uint32(1);
end
n.rng = x;
n.ba = zeros(3, 1);
n.bg = zeros(3, 1);
s0.imu_acc = zeros(3, 1); s0.imu_gyro = zeros(3, 1);
s0.cup_imu_acc = zeros(3, 1); s0.cup_imu_gyro = zeros(3, 1);
s0.q = zeros(18, 1); s0.qd = zeros(18, 1); s0.foot_force = zeros(4, 1);
N0 = N; N0.acc_nd = 0; N0.gyro_nd = 0; N0.enc = 0; N0.enc_vel = 0; N0.force = 0;
N0.acc_rw = N.acc_b0; N0.gyro_rw = N.gyro_b0;
[~, n] = sensorNoise(s0, n, N0, 1);   % one random-walk step of 1 s = the turn-on bias
end