function [fMpc, info, iA] = controlWMpc(est, gait, fh, bref, iA0, P)
%CONTROLWMPC One TS_MPC step of controller W: builds the SRBD state, the
%   reference (BodyRefBus.x_ref moved from the base to the CoM) and the foot
%   positions over the horizon (stance feet where they are, swinging feet at
%   their planned touchdown), then solves srbdMpc.
%   fMpc [3x4] forces of the first step (W); info from srbdMpc.
%#codegen
M = P.mpc;
n = M.n;
q = est.q_WB(:);
R = quatToR(q);
rpy = [atan2(R(3, 2), R(3, 3)); -asin(min(max(R(3, 1), -1), 1)); atan2(R(2, 1), R(1, 1))];
xref = bref.x_ref(:, M.lead + (1:n));
ch = gait.contact_horizon(:, M.lead + (1:n));
% yaw continuous with the reference
rpy(3) = xref(3, 1) + atan2(sin(rpy(3) - xref(3, 1)), cos(rpy(3) - xref(3, 1)));
comOff = est.com_W(:) - est.p_WB(:);
x0 = [rpy; est.com_W(:); R * est.w_B(:); est.v_WB(:)];
xref(4:6, :) = xref(4:6, :) + comOff;
rF = zeros(3, 4, n); own = false(4, n); hipC = zeros(3, 4);     % own: feet that stand where they are, for the leg length limit
for i = 1:4, hipC(:, i) = legGeom(i) - R' * comOff; end
for k = 1:n
    for i = 1:4
        if gait.stance(i) && ch(i, k) && all(ch(i, 1:k))
            pf = est.p_feet(:, i);          % still on the foot it stands on
            own(i, k) = true;
        else
            pf = fh.p_touchdown(:, i);      % after (or during) its swing
        end
        rF(:, i, k) = pf - xref(4:6, k);
    end
end
[fMpc, ~, info, iA] = srbdMpc(x0, xref, ch, rF, iA0, M, hipC, own);
end
