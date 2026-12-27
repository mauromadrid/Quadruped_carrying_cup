function [x, est, d] = iekfStep(x, s, pose0, E)
%IEKFSTEP One TS_CTRL step of the invariant EKF (contact-aided, right-
%   invariant, Hartley et al. 2020), on the same sensors, contact logic,
%   start-up and outputs as ekfStep, for the comparison. x.P holds the
%   invariant error covariance; est.P_base_diag is in the EKF's error
%   coordinates (iekfToEkf), so both filters are judged alike.
%#codegen
d.nis = zeros(4, 1);
d.slip = false(4, 1);
d.contact = false(4, 1);
if ~x.init
    [x0, ~, ~] = ekfStep(x, s, pose0, E);        % start-up logic of the EKF
    if x0.init
        T = iekfToEkf(x0);
        x0.P = T \ x0.P / T';                    % initial covariance in invariant coordinates
    end
    x = x0;
else
    x = iekfPredict(x, s, E);
    x = ekfContact(x, s, E);
    [x, d] = iekfUpdateLegs(x, s, E, d);
end
d.contact = x.contact;
xe = x;
if x.init
    T = iekfToEkf(x);
    xe.P = T * x.P * T';
    est = ekfOutput(xe, s, E);
else
    est = ekfOutput(ekfInit(s, pose0, E, true), s, E);
end
end