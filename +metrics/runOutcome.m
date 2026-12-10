function r = runOutcome(run, params, opts)
%RUNOUTCOME Fall, spill and goal outcome of one run (requirements section 1.5).
%   r = metrics.runOutcome(run, params) reads ground truth only (run.gt).
%   r = metrics.runOutcome(run, params, GoalBox=box, TimeLimit=T, Slope=s)
%
%   Fall: any non-foot contact, |roll| > 30 deg, pitch more than 30 deg away
%         from the local slope, or base height above the terrain below 50 %
%         of the nominal standing height.
%         Skeleton approximation (G0): the local slope is one value for the
%         whole run (opts.Slope, default params.env.slope of the scenario
%         env), and a pitch inside [-slope, +slope] counts as on-slope, so
%         landings and flights are not told apart yet. Terrain height under
%         the base is the mean of gt.terrain_h_feet.
%   Spill: wall rise >= freeboard while the cup is held.
%   Goal:  all four feet inside GoalBox = [xmin xmax ymin ymax zmin zmax] (W).
%          Without a GoalBox the goal counts as reached (e.g. standing tests).
%
%   r.success = goal reached within the time limit, no fall, no spill.
arguments
    run (1,1) struct
    params (1,1) struct = defaultParams()
    opts.GoalBox (1,:) double = []
    opts.TimeLimit (1,1) double = inf
    opts.Slope double = []
end
gt = run.gt;
t = gt.t(:);
st = gt.state;

% --- fall
rpy = quatToRpy(st.q_WB);
slope = opts.Slope;
if isempty(slope)
    slope = 0;
    if isfield(run, 'scenario') && isfield(run.scenario, 'env')
        env = double(run.scenario.env(1));
        if env >= 1 && env <= numel(params.env.slope)
            slope = params.env.slope(env);
        end
    end
end
pitchExcess = max(abs(rpy(:, 2)) - abs(slope), 0);
terrain = mean(gt.terrain_h_feet, 2);
height = st.p_WB(:, 3) - terrain;
hMin = params.fall.min_height_ratio * params.robot.base_height_stand;

causes = {'nonfoot_contact', 'roll', 'pitch', 'height'};
flags = [logical(gt.nonfoot_contact(:)), ...
         abs(rpy(:, 1)) > params.fall.max_roll, ...
         pitchExcess > params.fall.max_pitch_from_slope, ...
         height < hMin];
anyFall = any(flags, 2);
r.fall = any(anyFall);
r.fallTime = NaN;
r.fallCause = '';
if r.fall
    i = find(anyFall, 1);
    r.fallTime = t(i);
    r.fallCause = strjoin(causes(flags(i, :)), '+');
end

% --- spill
cup = gt.cup;
spilled = logical(cup.active(:)) & cup.wall_rise_est(:) >= params.cup.freeboard;
r.spill = any(spilled);
r.spillTime = NaN;
if r.spill
    r.spillTime = t(find(spilled, 1));
end

% --- goal
if isempty(opts.GoalBox)
    inGoal = true(size(t));
else
    b = opts.GoalBox;
    pf = st.p_feet;                         % N x 3 x 4
    inside = pf(:, 1, :) >= b(1) & pf(:, 1, :) <= b(2) & ...
             pf(:, 2, :) >= b(3) & pf(:, 2, :) <= b(4) & ...
             pf(:, 3, :) >= b(5) & pf(:, 3, :) <= b(6);
    inGoal = all(squeeze(inside), 2);
    if isrow(inGoal), inGoal = inGoal.'; end
end
i = find(inGoal & t <= opts.TimeLimit, 1);
r.goalReached = ~isempty(i);
r.goalTime = NaN;
if r.goalReached
    r.goalTime = t(i);
end

r.success = r.goalReached && ~r.fall && ~r.spill;
end
