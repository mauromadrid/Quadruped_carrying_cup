function [mdl, ports, file] = newOwnerModel(mdl)
%NEWOWNERMODEL Create an empty owner model with the root ports portSpec gives it.
%   [mdl, ports, file] = newOwnerModel('control_D') makes a new model linked
%   to interfaces.sldd and the shared config set, with one typed Inport and
%   Outport per signal of its slot (names, bus types, producer sample times).
%   ports.in.<sig> / ports.out.<sig> are the block paths; file is where the
%   model is saved (portSpec modelDir). The caller adds the logic and saves.
S = portSpec();
slot = [];
for k = 1:numel(S.slots)
    labels = S.slots(k).choices(:, 3);
    if any(strcmp(labels, mdl))
        slot = S.slots(k);
    end
end
assert(~isempty(slot), 'newOwnerModel:slot', '%s is not a choice of any slot', mdl);
in = slot.in; out = slot.out;
if isfield(S.portOverride, mdl)
    in = S.portOverride.(mdl).in;
    out = S.portOverride.(mdl).out;
end
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
file = fullfile(root, S.modelDir.(mdl), [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'DataDictionary', 'interfaces.sldd');
cref = Simulink.ConfigSetRef;
cref.Name = 'b2z1_configRef';
cref.SourceName = 'b2z1_config';
attachConfigSet(mdl, cref);
setActiveConfigSet(mdl, 'b2z1_configRef');
dd = Simulink.data.dictionary.open('interfaces.sldd');
ver = getValue(getEntry(getSection(dd, 'Design Data'), 'IFACE_VERSION'));
set_param(mdl, 'InitFcn', sprintf('checkIfaceVersion(''%s'', bdroot);', ver));
ports = struct('in', struct(), 'out', struct());
for i = 1:numel(in)
    r = table2struct(S.signals(strcmp(S.signals.name, in{i}), :));
    blk = [mdl '/' in{i}];
    y = 40 + (i - 1) * 60;
    add_block('simulink/Sources/In1', blk, 'Position', [40 y 70 y + 14]);
    set_param(blk, 'OutDataTypeStr', ['Bus: ' r.bus], 'BusOutputAsStruct', 'on', 'SampleTime', r.Ts);
    ports.in.(in{i}) = blk;
end
for i = 1:numel(out)
    r = table2struct(S.signals(strcmp(S.signals.name, out{i}), :));
    blk = [mdl '/' out{i}];
    y = 40 + (i - 1) * 60;
    add_block('simulink/Sinks/Out1', blk, 'Position', [900 y 930 y + 14]);
    set_param(blk, 'OutDataTypeStr', ['Bus: ' r.bus]);
    ports.out.(out{i}) = blk;
end
end