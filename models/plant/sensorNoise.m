function [s, n] = sensorNoise(s, n, N, dt)
%SENSORNOISE Add proprioceptive sensor noise to one SensorBus sample.
%   [s, n] = sensorNoise(s, n, N, dt): s SensorBus struct (ideal values),
%   n noise state from sensorNoiseInit, N params.sensors.noise, dt sample
%   time (s). Body and cup IMU: white noise (density x sqrt(1/dt)) plus a
%   bias that starts at n.ba, n.bg and drifts as a random walk; joint angles,
%   velocities and foot forces: white noise. The random numbers come from
%   a xorshift32 generator in n.rng, so a seed always gives the same noise,
%   in the plant (codegen) and in offline replays alike.
%   Used by plantSensors (cfg.noise) and by the estimator's offline tests,
%   which add noise to noise-free logs with known biases.
%#codegen
sq = sqrt(1 / dt);
[w, n.rng] = gaussN(n.rng, 6);
n.ba = n.ba + N.acc_rw * sqrt(dt) * w(1:3);
n.bg = n.bg + N.gyro_rw * sqrt(dt) * w(4:6);
[w, n.rng] = gaussN(n.rng, 6);
s.imu_acc = s.imu_acc + n.ba + N.acc_nd * sq * w(1:3);
s.imu_gyro = s.imu_gyro + n.bg + N.gyro_nd * sq * w(4:6);
[w, n.rng] = gaussN(n.rng, 6);
s.cup_imu_acc = s.cup_imu_acc + N.acc_nd * sq * w(1:3);
s.cup_imu_gyro = s.cup_imu_gyro + N.gyro_nd * sq * w(4:6);
[w, n.rng] = gaussN(n.rng, 36);
s.q = s.q + N.enc * w(1:18);
s.qd = s.qd + N.enc_vel * w(19:36);
[w, n.rng] = gaussN(n.rng, 4);
s.foot_force = max(s.foot_force + N.force * w, 0);
end

function [w, x] = gaussN(x, m)
% m standard normal numbers (Box-Muller on xorshift32 uniforms)
w = zeros(m, 1);
for k = 1:2:m
    [u1, x] = uniform(x);
    [u2, x] = uniform(x);
    r = sqrt(-2 * log(u1));
    w(k) = r * cos(2 * pi * u2);
    if k + 1 <= m
        w(k + 1) = r * sin(2 * pi * u2);
    end
end
end

function [u, x] = uniform(x)
% uniform in (0, 1], xorshift32 (Marsaglia 2003)
x = bitxor(x, bitshift(x, 13));
x = bitxor(x, bitshift(x, -17));
x = bitxor(x, bitshift(x, 5));
u = (double(x) + 1) / 4294967296;
end