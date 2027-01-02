function T = paddleSet(rows, opts)
%PADDLESET Only the paddle's pick-up, from the places where the final missions left the robot.
%   T = paddleSet() flies every row of docs/analysis/paddle-starts.csv (the 42 final missions
%   of 1 January: the robot's real place when it started to reach for the paddle and how
%   far its own estimate was off); paddleSet('missed') only the five in which the hand had
%   missed the paddle; paddleSet([1 4]) those rows. 'Slip', 1: the handle slips out once.
arguments
    rows = []
    opts.Slip (1,1) double = 0
    opts.StopTime (1,1) double = 19
end
A = readtable(fullfile(projectRoot(), 'docs', 'analysis', 'paddle-starts.csv'), 'TextType', 'string');
if isempty(rows), rows = 1:height(A); elseif ischar(rows), rows = find(~A.had_paddle)'; end
T = table();
for i = rows
    a = A(i, :); name = sprintf('paddle_%s_seed%d_slip%d', a.controller, a.seed, opts.Slip);
    try
        R = paddleRun([a.x a.y a.yaw], [a.err_x a.err_y a.err_z a.err_yaw], 'Seed', a.seed, 'Slip', opts.Slip, 'StopTime', opts.StopTime, 'Name', name);
        T = [T; table(a.controller, a.seed, opts.Slip, a.had_paddle, R.held, R.tries, 1e3 * R.miss, R.tHeld, R.tDone, string(R.lastMode), R.fall, ...
            'VariableNames', {'controller', 'seed', 'slip', 'had_paddle_before', 'held', 'closings', 'miss_mm', 't_held', 't_done', 'last_mode', 'fall'})]; %#ok<AGROW>
    catch e
        fprintf('FLIGHT ERROR %s: %s\n', name, getReport(e, 'extended', 'hyperlinks', 'off'));
    end
    Simulink.sdi.clear;
end
end
