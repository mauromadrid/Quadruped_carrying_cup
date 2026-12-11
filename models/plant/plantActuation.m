function [tau_net, tau_motor] = plantActuation(u, q, qd, P)
%PLANTACTUATION Hybrid joint command and motor model (contract section 6).
%   Per joint: tau_cmd = tau_ff + kp*(q_des - q) + kd*(qd_des - qd), or pure
%   damping in damping_mode; the gripper (entry 19) tracks gripper_cmd.
%   Motor model: torque-speed limit (full torque up to knee*w_max, falling
%   linearly to 0 at w_zero*w_max while motoring; full torque while braking),
%   then viscous + Coulomb friction. Armature is in the Simscape network.
%   tau_motor (19): torque after saturation (GroundTruthBus.tau_applied).
%   tau_net (19): what acts on the joint, tau_motor minus friction.
%   u = cmdVector(cmd) (the held 1 kHz command as one vector).
%#codegen
cmd.tau_ff = u(1:18); cmd.q_des = u(19:36); cmd.qd_des = u(37:54);
cmd.kp = u(55:72); cmd.kd = u(73:90); cmd.gripper_cmd = u(91);
cmd.gripper_force_max = u(92); cmd.damping_mode = u(93) > 0.5;
tau_cmd = zeros(19, 1);
if cmd.damping_mode
    tau_cmd(1:18) = -P.kd_safe .* qd(1:18);
else
    tau_cmd(1:18) = cmd.tau_ff + cmd.kp .* (cmd.q_des - q(1:18)) + cmd.kd .* (cmd.qd_des - qd(1:18));
end
% Gripper: jointGripper runs from 0 (closed) to -pi/2 (open); opening = -q.
tg = P.gripper.kp * (-cmd.gripper_cmd - q(19)) - P.gripper.kd * qd(19);
if cmd.gripper_force_max > 0
    tg = min(max(tg, -cmd.gripper_force_max), cmd.gripper_force_max);
end
tau_cmd(19) = tg;

tmax = P.motor.tau_max;
wmax = P.motor.w_max;
wabs = abs(qd);
frac = (P.motor.w_zero * wmax - wabs) ./ ((P.motor.w_zero - P.motor.knee) * wmax);
frac = min(max(frac, 0), 1);
motoring = tau_cmd .* qd > 0;
lim = tmax;
lim(motoring) = tmax(motoring) .* frac(motoring);
tau_motor = min(max(tau_cmd, -lim), lim);

tau_net = tau_motor - P.motor.b_visc .* qd - P.motor.tau_coul .* tanh(qd / P.motor.w_coul);
end
