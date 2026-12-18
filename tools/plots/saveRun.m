function file = saveRun(run, r, cfg, name, opts)
%SAVERUN Store one simulation in results/runs, one file per run, nothing left out.
%   file = saveRun(run, r, cfg, name) writes
%   results/runs/<yyyymmdd_HHMMSS>_<name>.mat with
%     run   every logged signal (metrics.loadRun), full logged rate, SI units;
%           enumerations as int32, so the file opens without the project
%     r     the outcome returned by the run helper
%     info  name, created, cfg (all settings), commit, uncommitted (true if the
%           code differed from that commit), matlab, enums (int32 -> name)
%   walkRun and keepUpRun call this after every run. Plot with plotRun.
arguments
    run (1,1) struct
    r struct = struct()
    cfg struct = struct()
    name (1,:) char = 'run'
    opts.Folder (1,:) char = fullfile(projectRoot(), 'results', 'runs')
end
if ~isfolder(opts.Folder), mkdir(opts.Folder); end
[run, enums] = plainEnums(run, struct());
now_ = datetime('now');
info = struct('name', name, 'created', char(now_, 'yyyy-MM-dd HH:mm:ss'), 'cfg', cfg, ...
    'commit', '', 'uncommitted', true, 'matlab', version, 'enums', enums);
[st, txt] = system(sprintf('git -C "%s" rev-parse --short HEAD', projectRoot()));
if st == 0
    info.commit = strtrim(txt);
    [st, txt] = system(sprintf('git -C "%s" status --porcelain -- models params interfaces robot tools +metrics', projectRoot()));
    info.uncommitted = st ~= 0 || ~isempty(strtrim(txt));
end
base = [char(now_, 'yyyyMMdd_HHmmss') '_' regexprep(name, '[^\w.-]', '_')];
file = fullfile(opts.Folder, [base '.mat']);
n = 1;
while isfile(file)                  % two runs finished in the same second
    n = n + 1;
    file = fullfile(opts.Folder, sprintf('%s_%d.mat', base, n));
end
save(file, 'run', 'r', 'info');
fprintf('Saved run: %s\n', file);
end

function [s, enums] = plainEnums(s, enums)
f = fieldnames(s);
for k = 1:numel(f)
    v = s.(f{k});
    if isstruct(v) && isscalar(v)
        [s.(f{k}), enums] = plainEnums(v, enums);
    elseif isenum(v)
        [m, names] = enumeration(v);
        enums.(class(v)) = struct('value', int32(m), 'name', {names});
        s.(f{k}) = int32(v);
    end
end
end
