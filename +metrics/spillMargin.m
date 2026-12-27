function r = spillMargin(run, params)
%SPILLMARGIN CUP-04 spill margin: 1 - max wall rise / freeboard while the cup is held.
%   r = metrics.spillMargin(run, params) reads run.gt.cup (true slosh state).
%   r.value     spill margin over the run (1 = calm, <= 0 = spilled), NaN if
%               the cup is never held
%   r.maxRise   max water rise at the wall, m
%   r.tMaxRise  time of the max rise, s
%   r.pass.must / r.pass.should   CUP-04 levels (> 0, >= 0.5)
arguments
    run (1,1) struct
    params (1,1) struct = defaultParams()
end
cup = run.gt.cup;
t = run.gt.t;
active = logical(cup.active(:));
rise = cup.wall_rise_est(:);

r = struct('value', NaN, 'maxRise', NaN, 'tMaxRise', NaN, ...
    'pass', struct('must', false, 'should', false));
if ~any(active)
    return
end
riseA = rise(active);
tA = t(active);
[r.maxRise, i] = max(riseA);
r.tMaxRise = tA(i);
r.value = 1 - r.maxRise / params.cup.freeboard;
lv = params.levels.spill_margin;
r.pass.must = r.value > lv.must;
r.pass.should = r.value >= lv.should;
end
