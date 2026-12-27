function slip = footSlipping(x, s, E)
%FOOTSLIPPING Kinematic slip check: a foot in contact whose velocity in W,
%   from the estimate and the encoders, v_f = v + C (w x fk + J qd), is above
%   E.v_slip horizontally is sliding (touchdown skids: up to 1.7 m/s in the
%   0.55 m/s trot). Its foot point gets the swing noise for that step, so it
%   is re-anchored as it slides, instead of pulling the base with it.
%#codegen
slip = false(4, 1);
w = s.imu_gyro - x.bg;
for i = 1:4
    if x.contact(i)
        k = 3*i-2:3*i;
        fk = legFK(s.q(k), i) - E.p_BI;
        vf = x.v + x.C * (cross(w, fk) + legJac(s.q(k), i) * s.qd(k));
        slip(i) = norm(vf(1:2)) > E.v_slip;
    end
end
end