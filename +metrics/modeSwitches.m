function r = modeSwitches(run, opts)
%MODESWITCHES MIS-02 mission time and MIS-03 smooth mode switches.
%   r = metrics.modeSwitches(run). The switches are the changes of
%   run.mission.mode (the mission command, only used to find the times; the
%   rest is run.gt). For each switch, within opts.Window after it:
%   r.jump    largest change of a joint torque within opts.Step, as a share of
%             the joint's effort limit (MIS-03: <= 0.20 Must, <= 0.10 Should).
%   r.before  the same in the opts.Window before the switch, for comparison: a
%             foot landing also changes the torques quickly.
%   r.dv      m/s, largest change of the base velocity from its value at the switch.
%   r.t, r.from, r.to    time and modes (int32) of each switch.
%   r.tDone   s, first time in mode DONE (NaN if never); MIS-02: <= 300 s Must.
%   r.pass.mis02 / mis03, r.should.mis02 / mis03 (a fall fails mis03).
arguments
    run (1,1) struct
    opts.Window (1,1) double = 0.1      % s
    opts.Step (1,1) double = 0.005      % s
end
mode = int32(run.mission.mode(:)); tm = run.mission.t(:);
k = find(diff(mode) ~= 0) + 1;
g = run.gt; t = g.t(:);
P = plantParams();
tauMax = P.motor.tau_max(1:18);
tau = double(g.tau_applied(:, 1:18)) ./ tauMax(:)';
n = max(round(opts.Step / median(diff(t))), 1);
r.t = tm(k); r.from = mode(k - 1); r.to = mode(k);
r.jump = zeros(numel(k), 1); r.before = r.jump; r.dv = r.jump;
for i = 1:numel(k)
    r.jump(i) = largest(tau(t >= r.t(i) - opts.Step & t <= r.t(i) + opts.Window, :), n);
    r.before(i) = largest(tau(t >= r.t(i) - opts.Window & t < r.t(i), :), n);
    in = find(t >= r.t(i) & t <= r.t(i) + opts.Window);
    v = double(g.state.v_WB(in, :));
    r.dv(i) = max([0; vecnorm(v - v(1, :), 2, 2)]);
end
kd = find(mode == int32(MissionMode.DONE), 1);
r.tDone = NaN;
if ~isempty(kd), r.tDone = tm(kd); end
o = metrics.runOutcome(run);
r.pass = struct('mis02', r.tDone <= 300, 'mis03', all(r.jump <= 0.20) && ~o.fall);
r.should = struct('mis02', r.tDone <= 180, 'mis03', all(r.jump <= 0.10) && ~o.fall);
end

function m = largest(x, n)
% Largest change of any column over n samples.
m = 0;
if size(x, 1) > n
    m = max(abs(x(n + 1:end, :) - x(1:end - n, :)), [], 'all');
end
end
