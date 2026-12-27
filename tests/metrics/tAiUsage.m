classdef tAiUsage < matlab.unittest.TestCase
    % aiUsageReport (DEL-03): the action log and git history map every component.
    methods (Test)
        function everyComponentHasAnAreaAndTheShareIsRight(tc)
            R = aiUsageReport('Write', false);
            F = R.files;
            tc.verifyGreaterThan(height(F), 100);
            tc.verifyEqual(R.coverage, mean(F.built_with_ai), 'AbsTol', 1e-12);
            tc.verifyTrue(all(F.area ~= ""));
            tc.verifyEqual(F.area(F.file == "models/planning/planningStep.m"), "3 Motion planning");
            tc.verifyEqual(F.area(F.file == "+metrics/shinContact.m"), "7 Test & verification");
            tc.verifyGreaterThan(F.actions(F.file == "models/planning/planningStep.m"), 0);
        end

        function readsATinyLogAndSkipsBrokenLines(tc)
            d = tc.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture).Folder;
            log = fullfile(d, 'log.jsonl');
            fid = fopen(log, 'w');
            fprintf(fid, '%s\n', '{"ts":"2026-12-10T10:00:00Z","session":"s1","tool":"Write","target":"models/planning/planningStep.m"}');
            fprintf(fid, '%s\n', '{"ts":"2026-12-11T10:00:00Z","session":"s1","tool":"Ed');
            fprintf(fid, '%s\n', '{"ts":"2026-12-12T10:00:00Z","session":"s2","tool":"PowerShell","detail":"edit planningStep.m"}');
            fclose(fid);
            out = fullfile(d, 'AI_USAGE.md');
            R = aiUsageReport('Log', log, 'Out', out);
            tc.verifyEqual(R.actions, 2);
            tc.verifyEqual(numel(R.sessions), 2);
            k = R.files.file == "models/planning/planningStep.m";
            tc.verifyEqual(R.files.actions(k), 2);
            tc.verifyEqual(R.files.first(k), "2026-12-10");
            tc.verifyTrue(contains(fileread(out), 'built with AI'));
        end
    end
end