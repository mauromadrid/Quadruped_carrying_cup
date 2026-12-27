function missionSet(seeds, out, varargin)
%MISSIONSET Full missions one after another, each with its report (missionReport).
%   missionSet([3 4], folder) flies seeds 3 and 4 on the EKF and moves the saved
%   runs to folder (the main copy's results/runs, '' = leave them). More name/value
%   pairs go to missionRun. A flight that errors is reported and the next one goes on.
arguments
    seeds (1,:) double
    out (1,:) char = ''
end
arguments (Repeating)
    varargin
end
for sd = seeds
    t0 = tic;
    try
        [~, run] = missionRun(sd, 'StateSource', 'EKF', 'StopTime', 95, varargin{:});
        missionReport(run, sd);
    catch e
        fprintf('FLIGHT ERROR seed %d: %s\n', sd, getReport(e, 'extended', 'hyperlinks', 'off'));
    end
    clear run
    if ~isempty(out)
        d = dir(fullfile(projectRoot(), 'results', 'runs', '*mission*.mat'));
        for k = 1:numel(d), movefile(fullfile(d(k).folder, d(k).name), out); end
    end
    Simulink.sdi.clear;                    % else every run stays in memory
    fprintf('FLIGHT END seed %d after %.0f min\n', sd, toc(t0) / 60);
end
end
