function J = legJac(q, leg)
%LEGJAC Foot position Jacobian d(legFK)/dq (base frame, 3 x 3).
%#codegen
J = zeros(3, 3);
h = 1e-6;
for k = 1:3
    dq = zeros(3, 1);
    dq(k) = h;
    J(:, k) = (legFK(q + dq, leg) - legFK(q - dq, leg)) / (2 * h);
end
end