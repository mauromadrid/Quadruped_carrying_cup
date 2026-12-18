function x = ekfState0()
%EKFSTATE0 Empty filter state (x.init false): the filter initialises itself
%   on its first sample (ekfInit). Fixes the state's types for code generation.
%#codegen
x.p = zeros(3, 1); x.v = zeros(3, 1); x.C = eye(3); x.r = zeros(3, 4);
x.ba = zeros(3, 1); x.bg = zeros(3, 1); x.P = eye(27);
x.contact = false(4, 1); x.init = false; x.quiet = 0; x.loaded = 0;
end