function [p, v, F] = ballFlight(p, v, T, kd)
%BALLFLIGHT Ball flight with gravity and quadratic drag over T seconds (RK2,
%   steps of at most 5 ms). F (6 x 6) is the state transition Jacobian of
%   [p; v] (first order), for the ball EKF. Shared by Perception (ball EKF)
%   and Planning (strike planner).
%#codegen
n = max(1, ceil(abs(T) / 0.005));
h = T / n;
F = eye(6);
for k = 1:n
    a1 = acc(v, kd);
    vm = v + 0.5 * h * a1;
    a2 = acc(vm, kd);
    p = p + h * vm;
    v = v + h * a2;
    if nargout > 2
        sp = norm(vm);
        if sp > 1e-9
            Ja = -kd * (sp * eye(3) + (vm * vm') / sp);
        else
            Ja = zeros(3);
        end
        Fk = [eye(3), h * eye(3); zeros(3), eye(3) + h * Ja];
        F = Fk * F;
    end
end
end

function a = acc(v, kd)
a = [0; 0; -9.81] - kd * norm(v) * v;
end
