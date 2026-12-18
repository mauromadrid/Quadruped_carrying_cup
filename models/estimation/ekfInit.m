function x = ekfInit(s, pose0, E, level)
%EKFINIT Filter state at the first sample, robot standing on its four feet.
%   s SensorBus, pose0 = [x y z yaw] start pose (ground point under
%   base_link and heading, W: the world frame is defined by the start, as on
%   a real robot), E estimationParams. Roll and pitch come from the
%   accelerometer (gravity), or are taken as zero when level is true (the
%   robot started walking before it stood still; start pose on level ground,
%   larger initial roll/pitch sigma E.sig0.rp_level), height from leg kinematics with the feet on the
%   ground at z = pose0(3).
%   x.p, x.v (IMU, W), x.C (IMU -> W), x.r [3x4] foot sphere centres (W), x.ba, x.bg (IMU),
%   x.P 27x27 error covariance [dp dv dth dr1..dr4 dba dbg], x.contact [4x1].
%#codegen
x = ekfState0();                         % fixes the field order for code generation
f = s.imu_acc;
roll = atan2(f(2), f(3));
pitch = atan2(-f(1), sqrt(f(2)^2 + f(3)^2));
srp = E.sig0.rp;
if level
    roll = 0; pitch = 0; srp = E.sig0.rp_level;
end
yaw = pose0(4);
C = rotZ(yaw) * rotY(pitch) * rotX(roll);
fk = zeros(3, 4);
for i = 1:4
    fk(:, i) = legFK(s.q(3*i-2:3*i), i) - E.p_BI;
end
x.p = [pose0(1); pose0(2); 0] + C * E.p_BI;
zf = mean(x.p(3) + [0 0 1] * C * fk);
x.p(3) = x.p(3) + pose0(3) + E.r_foot - zf;
x.v = zeros(3, 1);
x.C = C;
x.r = x.p + C * fk;
x.ba = zeros(3, 1);
x.bg = zeros(3, 1);
S = E.sig0;
x.P = diag([S.p * ones(1, 3), S.v * ones(1, 3), srp, srp, S.yaw, S.r * ones(1, 12), ...
    S.ba * ones(1, 3), S.bg * ones(1, 3)] .^ 2);
x.contact = s.foot_force(:) > E.f_on;
x.init = true;
x.quiet = 0;
x.loaded = 0;
end

function R = rotX(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rotY(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end

function R = rotZ(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end