function [p, v] = ballFlightSpin(p, v, w, T, B)
%BALLFLIGHTSPIN Ball flight over T seconds with gravity, quadratic drag B.kd and
%   the Magnus force B.km (w x v); spin w (rad/s) constant in flight. RK2, steps
%   of at most 5 ms, as ballFlight (the same result for w = 0).
%#codegen
n = max(1, ceil(abs(T) / 0.005));
h = T / n;
for k = 1:n
    vm = v + 0.5 * h * acc(v, w, B);
    p = p + h * vm;
    v = v + h * acc(vm, w, B);
end
end

function a = acc(v, w, B)
a = [0; 0; -9.81] - B.kd * norm(v) * v + B.km * [w(2) * v(3) - w(3) * v(2); w(3) * v(1) - w(1) * v(3); w(1) * v(2) - w(2) * v(1)];
end
