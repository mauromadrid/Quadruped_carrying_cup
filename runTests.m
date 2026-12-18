function results = runTests(suite)
%RUNTESTS One command for the checks: interface compliance, smoke suite, metric unit tests, plant.
%   results = runTests          % everything (unit + interfaces + smoke + plant)
%   results = runTests('unit')  % metrics, control, perception, estimation and saved-run unit tests (~2 min)
%   results = runTests('interfaces')
%   results = runTests('smoke')
%   results = runTests('plant')  % G1 plant: 10 s stand, NFR-01, NFR-02 (~2 min)
%   results = runTests('walk')   % G2: controller D trot, crawl, Mission run (~40 min, not in 'all')
%   From a shell:  matlab -batch "setupProject; runTests"
%   In batch mode the exit status is non-zero if any test fails.
arguments
    suite (1,:) char {mustBeMember(suite, {'all', 'unit', 'interfaces', 'smoke', 'plant', 'walk'})} = 'all'
end
import matlab.unittest.TestSuite
import matlab.unittest.TestRunner

root = fileparts(mfilename('fullpath'));
if isempty(which('portSpec'))
    setupProject();
end
folders = struct('unit', {{fullfile(root, 'tests', 'metrics'), fullfile(root, 'tests', 'control'), fullfile(root, 'tests', 'perception'), fullfile(root, 'tests', 'estimation'), fullfile(root, 'tests', 'plots')}}, ...
    'interfaces', fullfile(root, 'tests', 'interfaces'), ...
    'smoke', fullfile(root, 'tests', 'smoke'), ...
    'plant', fullfile(root, 'tests', 'plant'), 'walk', fullfile(root, 'tests', 'walk'));
if strcmp(suite, 'all')
    names = {'unit', 'interfaces', 'smoke', 'plant'};
else
    names = {suite};
end
s = matlab.unittest.Test.empty;
for k = 1:numel(names)
    f = cellstr(folders.(names{k}));
    for j = 1:numel(f)
        s = [s, TestSuite.fromFolder(f{j})]; %#ok<AGROW>
    end
end

if any(ismember(names, {'smoke', 'plant'}))
    compilePlant();   % before the interface tests, see its help
end

runner = TestRunner.withTextOutput;
results = runner.run(s);
failed = results([results.Failed]);
for k = 1:numel(failed)
    fprintf('FAILED: %s\n', failed(k).Name);
end
fprintf('\n%d passed, %d failed, %d incomplete (%.0f s)\n', nnz([results.Passed]), ...
    nnz([results.Failed]), nnz([results.Incomplete]), sum([results.Duration]));
if batchStartupOptionUsed && any([results.Failed])
    exit(1);
end
end
