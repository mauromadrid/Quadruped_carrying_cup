classdef tReplayRun < matlab.unittest.TestCase
    % replayRun: one picture of a saved stair run, with every panel drawn.
    methods (Test)
        function drawsOnePictureOfASavedRun(tc)
            runs = dir(fullfile(projectRoot(), 'results', 'runs', '*S17*cup*.mat'));
            tc.assumeNotEmpty(runs, 'no saved S17 cup run on this machine');
            [~, i] = max([runs.datenum]);
            out = [tempname '.png'];
            tc.addTeardown(@() delete(out));
            replayRun(fullfile(runs(i).folder, runs(i).name), 'Frame', 10, 'Out', out);
            tc.verifyTrue(isfile(out));
            im = imread(out);
            tc.verifyGreaterThan(size(im, 2), 1200);
            % the lidar colours are there: orange (front) and blue (rear) pixels
            r = double(im(:, :, 1)); g = double(im(:, :, 2)); b = double(im(:, :, 3));
            tc.verifyGreaterThan(nnz(r > 200 & g > 100 & g < 150 & b < 60), 500, 'front lidar points');
            tc.verifyGreaterThan(nnz(b > 180 & r < 60), 500, 'rear lidar points');
        end
    end
end