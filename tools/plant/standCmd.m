function cmd = standCmd(opts)
%STANDCMD ActuatorCmdBus for a static stand: joint PD on q_stand plus a
%   feedforward that carries the weight equally on the four feet
%   (tau_ff = g_joints - sum J_foot' * [0 0 m g/4]).
arguments
    opts.KpLeg (1,1) double = 300
    opts.KdLeg (1,1) double = 8
    opts.KpArm (1,1) double = 60
    opts.KdArm (1,1) double = 2
    opts.FeedForward (1,1) logical = true
end
dd = Simulink.data.dictionary.open('interfaces.sldd');
cmd = Simulink.Bus.createMATLABStruct('ActuatorCmdBus', [], [1 1], dd);
p = defaultParams();
cmd.valid = true;
cmd.q_des = p.robot.q_stand(:);
cmd.kp = [opts.KpLeg * ones(12, 1); opts.KpArm * ones(6, 1)];
cmd.kd = [opts.KdLeg * ones(12, 1); opts.KdArm * ones(6, 1)];
if opts.FeedForward
    cmd.tau_ff = standTorques(cmd.q_des);
end
end

function tau = standTorques(q18)
% Floating-base equilibrium with equal vertical foot forces.
rb = b2z1Tree('floating');
[~, idx] = b2z1JointMap(rb);
q = homeConfiguration(rb);
q(1:7) = [1 0 0 0 0 0 0.55]';        % floating joint: [quat wxyz; xyz]
q(idx) = q18;
m = 0;
for k = 1:rb.NumBodies, m = m + rb.Bodies{k}.Mass; end
gq = gravityTorque(rb, q);            % generalized gravity, size of qd
tau = zeros(18, 1);
feet = {'FR_foot', 'FL_foot', 'RR_foot', 'RL_foot'};
J = 0;
for f = 1:4
    Jf = geometricJacobian(rb, q, feet{f});   % [w; v] rows, velocity columns
    J = J + Jf(4:6, :)' * [0; 0; m * 9.81 / 4];
end
g = gq - J;
vIdx = velocityIndex(rb, idx);
tau = g(vIdx);
end

function v = velocityIndex(rb, qIdx)
% Floating joint has 7 position but 6 velocity coordinates.
v = qIdx - 1;
assert(strcmp(rb.Bodies{1}.Joint.Type, 'floating'));
end
