function c = armCoriolis(q, qd, mPay, comPay)
%ARMCORIOLIS Centrifugal and Coriolis joint torques of the Z1 (6x1), fixed base.
%   c = Mdot qd - 1/2 d/dq (qd' M qd), with M from armMass by central differences.
%#codegen
c = zeros(6, 1);
if max(abs(qd)) < 0.3, return, end         % below about 0.05 N m
h = 1e-4;
for k = 1:6
    d = zeros(6, 1); d(k) = h;
    D = (armMass(q + d, mPay, comPay) - armMass(q - d, mPay, comPay)) / (2 * h);
    c = c + D * qd * qd(k);
    c(k) = c(k) - 0.5 * qd' * D * qd;
end
end
