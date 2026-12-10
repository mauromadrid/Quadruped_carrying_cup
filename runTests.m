function results = runTests(suite)
%RUNTESTS One command for the G0 checks: interface compliance, smoke suite, metric unit tests.
%   results = runTests          % everything (unit + interfaces + smoke)
%   results = runTests('unit')  % +metrics unit tests only (seconds)
%   results = runTests('interfaces')
%   results = runTests('smoke')
%   From a shell:  matlab -batch "setupProject; runTests"
%   In batch mode the exit status is non-zero if any test fails.
arguments
    suite (1,:) char {mustBeMember(suite, {'all', 'unit', 'interfaces', 'smoke'})} = 'all'
end
import matlab.unittest.TestSuite
import matlab.unittest.TestRunner

root = fileparts(mfilename('fullpath'));
if isempty(which('portSpec'))
    setupProject();
end
folders = struct('unit', fullfile(root, 'tests', 'metrics'), ...
    'interfaces', fullfile(root, 'tests', 'interfaces'), ...
    'smoke', fullfile(root, 'tests', 'smoke'));
if strcmp(suite, 'all')
    names = {'unit', 'interfaces', 'smoke'};
else
    names = {suite};
end
s = matlab.unittest.Test.empty;
for k = 1:numel(names)
    s = [s, TestSuite.fromFolder(folders.(names{k}))]; %#ok<AGROW>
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
