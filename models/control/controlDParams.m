function P = controlDParams()
%CONTROLDPARAMS Parameters of the decoupled baseline controller D.
%   Legs: joint PD to inverse-kinematics targets (stance feet held where they
%   landed, relative to the reference body pose; swing feet on a world-frame
%   trajectory) plus stance torques J' f from a virtual-model force
%   distribution. Arm: joint PD on the nominal posture with gravity
%   feedforward. The arm is not coordinated with the legs (decoupled).
p = defaultParams();
st = standCmd();
P.q_stand = p.robot.q_stand(:);
P.mass = robotMass();
P.g = 9.81;
P.kp_stance = 40;   P.kd_stance = 3;    % stance: mostly force control, weak joint PD
P.kp_swing = 200;   P.kd_swing = 5;
P.td_depth = 0.02;   % m, swing target ends this far below the planned foothold
P.td_preload = 0.005; % m, stance anchor below the ground
P.u_freeze = 0.6;     % swing phase after which the target stops following the planner
P.u_xy = [0.1 0.8];   % swing phase window of the horizontal motion
P.kp_arm = 60;      P.kd_arm = 2;
P.tau_arm = st.tau_ff(13:18);
% Virtual model: body wrench from pose error (W), distributed on stance feet
P.Kp_pos = [1500; 1500; 5000];   P.Kd_pos = [300; 300; 500];
P.Kp_rot = [1000; 1000; 300];    P.Kd_rot = [80; 80; 30];
P.alpha = 1e-3;                  % force regularisation
P.mu = 0.4;                      % friction cone used for clipping (below set R min)
P.fz_max = 1200;                 % N per foot
P.tpl.cmd = Simulink.Bus.createMATLABStruct('ActuatorCmdBus', [], [1 1], dd());
P.tpl.diag = Simulink.Bus.createMATLABStruct('ControlDiagBus', [], [1 1], dd());
end

function d = dd()
d = Simulink.data.dictionary.open('interfaces.sldd');
end

function m = robotMass()
rb = b2z1Tree('floating');
m = 0;
for k = 1:rb.NumBodies
    m = m + rb.Bodies{k}.Mass;
end
end