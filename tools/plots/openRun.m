function [run, info, r, file] = openRun(which)
%OPENRUN Load a run saved by saveRun.
%   openRun            the newest run
%   openRun('S17')     the newest run whose file name contains the text
%   openRun(file)      that file
%   openRun('list')    prints the saved runs, newest last
arguments
    which (1,:) char = ''
end
folder = fullfile(projectRoot(), 'results', 'runs');
if isfile(which)
    file = which;
else
    d = dir(fullfile(folder, '*.mat'));
    [~, i] = sort({d.name});            % names start with the time
    d = d(i);
    if strcmp(which, 'list')
        for k = 1:numel(d), fprintf('%6.1f MB  %s\n', d(k).bytes / 1e6, d(k).name); end
        return
    end
    d = d(contains({d.name}, which));
    assert(~isempty(d), 'No saved run matches "%s" in %s', which, folder);
    file = fullfile(folder, d(end).name);
end
L = load(file, 'run', 'r', 'info');
run = L.run; info = L.info; r = L.r;
end
