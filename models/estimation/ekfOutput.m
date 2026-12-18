function est = ekfOutput(x, s, E)
%EKFOUTPUT RobotStateBus from the filter state (IMU -> base_link, feet and
%   TCP by forward kinematics, covariance diagonal pos, rpy, vel, gyro bias).
%#codegen
est = E.tpl.est;
est.t = s.t;
est.valid = x.init;
est.source = StateSourceType.EKF;
C = x.C;                                     % R_BI = I: base and IMU share orientation
w = s.imu_gyro - x.bg;
est.p_WB = x.p - C * E.p_BI;
est.q_WB = rotToQuat(C);
est.v_WB = x.v - C * cross(w, E.p_BI);
est.w_B = w;
est.a_WB = C * (s.imu_acc - x.ba) + [0; 0; -E.g];
est.q = s.q;
est.qd = s.qd;
est.gripper_q = s.gripper_q;
for i = 1:4
    jj = 3*i-2:3*i;
    fkB = legFK(s.q(jj), i);
    est.p_feet(:, i) = est.p_WB + C * fkB;
    est.v_feet(:, i) = est.v_WB + C * (cross(w, fkB) + legJac(s.q(jj), i) * s.qd(jj));
end
est.contact = x.contact;
est.contact_prob = min(max((s.foot_force(:) - E.f_off) / (E.f_on - E.f_off), 0), 1);
[pT, RT, JT] = armFk(s.q(13:18));
est.p_tcp = est.p_WB + C * pT;
est.q_tcp = rotToQuat(C * RT);
tw = JT * s.qd(13:18);
est.twist_tcp = [est.v_WB + C * (cross(w, pT) + tw(1:3)); C * (w + tw(4:6))];
if s.holding
    est.held_object = ObjectId.CUP;
else
    est.held_object = ObjectId.NONE;
end
est.com_W = est.p_WB + C * E.com_B;
dP = diag(x.P);
est.P_base_diag = [dP(1:3); dP(7:9); dP(4:6); dP(25:27)];
end
