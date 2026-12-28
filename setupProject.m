function setupProject(opts)
%SETUPPROJECT Put the repo on the MATLAB path and prepare the session.
%   Run once per MATLAB session from the repo root:
%       setupProject
%   - adds the repo folders to the path
%   - initialises the Simulink Agentic Toolkit (satk_initialize) if installed
%   - generates interfaces/interfaces.sldd if it is missing (or Rebuild=true)
arguments
    opts.Rebuild (1,1) logical = false
end
root = fileparts(mfilename('fullpath'));
addpath(root);   % +metrics package and top-level scripts
dirs = {'interfaces', 'params', 'tools/build', 'tools/plant', 'tools/control', 'tools/planning', 'tools/mission', 'tools/perception', 'tools/estimation', 'tools/plots', 'tools/flights', 'tools/tennis', 'tools/ai', 'robot'};
for k = 1:numel(dirs)
    addpath(fullfile(root, dirs{k}));
end
addpath(genpath(fullfile(root, 'models')));
addpath(genpath(fullfile(root, 'tests')));

% Robot meshes (third_party, fetched by tools/plant/fetchUnitreeDescriptions.m):
% the plant references them by file name.
meshes = fullfile(root, 'third_party', 'unitree_ros', 'robots', ...
    {'b2_description/meshes', 'z1_description/meshes/visual'});
if all(cellfun(@isfolder, meshes))
    addpath(meshes{:});
else
    warning('b2z1:meshes', 'Robot meshes missing: run fetchUnitreeDescriptions to simulate the plant.');
end

% Simulink Agentic Toolkit: exposes the model tools to Claude Code.
satk = fullfile(getenv('USERPROFILE'), '.matlab', 'agentic-toolkits', 'simulink');
if exist('satk_initialize', 'file') ~= 6 && isfolder(satk)   % 6 = P-file
    addpath(satk);
end
if exist('satk_initialize', 'file')
    try
        evalc('satk_initialize');   % quiet: it prints a notice when already initialised
    catch err
        if ~contains(err.message, 'already initialized')
            rethrow(err);
        end
    end
else
    warning('b2z1:satk', 'Simulink Agentic Toolkit not found; model tools unavailable.');
end

% Build artifacts outside the source tree.
cacheDir = fullfile(root, 'work');
if ~isfolder(cacheDir), mkdir(cacheDir); end
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, ...
    'createDir', true);

% The compiled plant (Accelerator) is built with batch files in the current
% folder; this Windows variable, set by some agent shells, blocks them.
setenv('NoDefaultCurrentDirectoryInExePath', '');

% Regenerate the dictionary when missing or older than its definition.
ddFile = dir(fullfile(root, 'interfaces', 'interfaces.sldd'));
srcFile = dir(fullfile(root, 'interfaces', 'defineInterfaces.m'));
if opts.Rebuild || isempty(ddFile) || srcFile.datenum > ddFile.datenum
    defineInterfaces();
end
end
