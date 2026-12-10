function checkIfaceVersion(expected, modelName)
%CHECKIFACEVERSION Error if interfaces.sldd does not carry the expected IFACE_VERSION.
%   Called from every model's InitFcn (interface contracts section 9):
%       checkIfaceVersion('1.0', bdroot)
arguments
    expected (1,:) char
    modelName (1,:) char = ''
end
dd = Simulink.data.dictionary.open('interfaces.sldd');
actual = getValue(getEntry(getSection(dd, 'Design Data'), 'IFACE_VERSION'));
if ~strcmp(actual, expected)
    error('b2z1:ifaceVersion', ...
        'Model %s was built for IFACE_VERSION %s but interfaces.sldd is %s. Update the model or regenerate the dictionary.', ...
        modelName, expected, actual);
end
end
