function root = projectRoot()
%PROJECTROOT Absolute path of the repository root.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
