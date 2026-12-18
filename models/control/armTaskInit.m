function sa = armTaskInit()
%ARMTASKINIT State of armTask (arm task-space command).
%#codegen
sa.active = false;
sa.q = zeros(6, 1);
sa.qd = zeros(6, 1);
sa.ref = struct('c', zeros(3, 1), 'v', zeros(3, 1), 'a', zeros(3, 1), 'n', [0; 0; 1], 't_ret', 0, 'init', false, ...
    'cT', zeros(3, 1), 'vf', zeros(3, 1), 't_hit', 0, 'nT', [0; 0; 1]);
sa.carry = struct('active', false, 'q', zeros(6, 1), 'qd', zeros(6, 1), 'qdd', zeros(6, 1), ...
    'aB', zeros(3, 1), 'w', zeros(3, 1), 'al', zeros(3, 1), 'p', zeros(3, 1), 'te', 0);   % armCarry
end
