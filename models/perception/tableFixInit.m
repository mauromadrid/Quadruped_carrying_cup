function s = tableFixInit(fx)
%TABLEFIXINIT State of tableFix before the first frame; fx: empty TableFixBus.
%#codegen
s = struct('n', 0, 'k', 0, 't_next', 0, 'p', zeros(6000, 3), 'fx', fx);
end
