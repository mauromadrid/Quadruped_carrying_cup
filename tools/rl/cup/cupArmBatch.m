function [TAU, RISE, GO, STILL] = cupArmBatch(reset, ctl, t, kw, Y, YE, P)
%CUPARMBATCH The project's cup path (rlCup), arm controller (armTask) and water model (plantSlosh) for N robots in MuJoCo.
% Y (69 x N): base p, q, v (W), turn rate (body), a (W), 18 joint angles, 18 speeds, cup frame q, p, v, w, a (W).
% YE (52 x N): the first 52 rows as the robot estimates them. Commands reach the joints one controller step (2 ms) later, as in the plant.
% Called every millisecond; ctl > 0.5 on the steps of the 500 Hz controller. reset > 0.5: all robots start anew.
%#codegen
N = size(Y, 2);
persistent s sa cmd old x
if isempty(s) || reset > 0.5
    s = repmat(rlLegsInit(P.ee), 1, N); sa = repmat(armTaskInit(), 1, N); cmd = repmat(P.cmd, 1, N); old = cmd; x = zeros(4, N);
end
TAU = zeros(6, N); RISE = zeros(1, N); GO = zeros(1, N); STILL = zeros(2, N);
for i = 1:N
    y = YE(:, i); est = P.est;
    est.p_WB(:) = y(1:3); est.q_WB(:) = y(4:7); est.v_WB(:) = y(8:10); est.w_B(:) = y(11:13); est.a_WB(:) = y(14:16);
    est.q(1:18) = y(17:34); est.qd(1:18) = y(35:52); est.p_tcp(:) = Y(57:59, i); est.gripper_q = 0;
    y = Y(:, i); cup = y(53:68);
    if ctl > 0.5
        ee = P.ee; fh = P.fh;
        [ee, fh, s(i)] = rlCup(s(i), t, est, ee, fh, P.rl);
        s(i).on = s(i).go;
        Rc = quatToR(cup(1:4)); wc = Rc' * cup(11:13);
        cs = P.cup0; cs.active(:) = true; cs.slosh_rate(:) = kw * (x(3:4, i) - wc(1:2));      % kw 1: the water swing is known, 0: no water damping by the arm
        old(i) = cmd(i);
        [cmd(i), sa(i)] = armTask(sa(i), t, cmd(i), est, ee, P.ctl, fh, cs);
    end
    c = old(i); j = 13:18; q = y(29:34); qd = y(47:52);
    tau = c.tau_ff(j) + c.kp(j) .* (c.q_des(j) - q) + c.kd(j) .* (c.qd_des(j) - qd);
    M = P.plant.motor; wm = M.w_max(j); lim = M.tau_max(j);
    fr = min(max((M.w_zero * wm - abs(qd)) ./ ((M.w_zero - M.knee) * wm), 0), 1);
    k = tau .* qd > 0; lim(k) = lim(k) .* fr(k);
    TAU(:, i) = min(max(tau, -lim), lim);
    [dx, out] = plantSlosh(x(:, i), cup, P.plant);
    x(3:4, i) = x(3:4, i) + 1e-3 * dx(3:4);                      % speed first, then angle: adds no energy
    x(1:2, i) = x(1:2, i) + 1e-3 * (x(3:4, i) - (x(3:4, i) - 1e-3 * dx(3:4)) + dx(1:2));
    RISE(i) = out(6); GO(i) = double(s(i).go); STILL(:, i) = x(1:2, i);
end
end
