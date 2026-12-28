function returnSet(seeds, nBalls, varargin)
%RETURNSET Table tennis flights one after another (FUN-02 on set R), one line each.
%   returnSet(1:10, 10) flies seeds 1 to 10 with 10 balls each; more name/value
%   pairs go to returnRun. A flight that errors is reported and the next one goes on.
for s = seeds
    try
        returnRun(nBalls, 'Seed', s, varargin{:});
    catch e
        fprintf('FLIGHT ERROR seed %d: %s\n', s, getReport(e, 'extended', 'hyperlinks', 'off'));
    end
    Simulink.sdi.clear;
end
fprintf('SET END\n');
end
