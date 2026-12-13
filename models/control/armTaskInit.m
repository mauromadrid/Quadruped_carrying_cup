function sa = armTaskInit()
%ARMTASKINIT State of armTask (arm task-space command).
%#codegen
sa.active = false;
sa.q = zeros(6, 1);
sa.qd = zeros(6, 1);
sa.ref = struct('c', zeros(3, 1), 'v', zeros(3, 1), 'a', zeros(3, 1), 'n', [0; 0; 1], 't_ret', 0, 'init', false, ...
    'cT', zeros(3, 1), 'vf', zeros(3, 1), 't_hit', 0, 'nT', [0; 0; 1]);
end
