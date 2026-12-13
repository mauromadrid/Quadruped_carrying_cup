function s = controlWInit()
%CONTROLWINIT State of controller W's TS_CTRL step before its first call:
%   D's state plus the warm start of the force QP.
%#codegen
s = controlDInit();
s.iA_qp = false(48, 1);
end
