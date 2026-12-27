function trotEkf(tag, seeds, rebuild, goalX, start, x0)
% trot stair runs for seeds, named S17_<dir>_W_EKF_<tag>[_s<seed>], with the summary line
if nargin < 4, goalX = 3.0; end
if nargin < 5, start = []; end
if nargin < 6, x0 = []; end
for sd = seeds
  nm = tag; if sd > 0, nm = sprintf('%s_s%d', tag, sd); end
  if isempty(start), full = ['S17_up_W_EKF_' nm]; else, full = ['S17_down_W_EKF_' nm]; end
  try
    args = {'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W', 'StateSource', 'EKF', 'Seed', sd, 'Rebuild', rebuild, 'Name', full};
    if ~isempty(start), args = [args, {'Start', start, 'GoalYaw', 0}]; end
    if ~isempty(x0), args = [args, {'Start', [x0 0 0 0]}]; end
    walkRun('TROT', goalX, 15, args{:});
    trotCheck(nm);
  catch e
    disp(getReport(e, 'basic', 'hyperlinks', 'off'));
  end
  rebuild = 'off';
end
end