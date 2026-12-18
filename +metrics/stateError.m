function r = stateError(gt, est, opts)
%STATEERROR Base state estimation error against ground truth (EST-01..04, 06).
%   r = metrics.stateError(gt, est) with gt = run.gt.state and est = run.est
%   (RobotStateBus logs, time first: p_WB N x 3, q_WB N x 4, v_WB N x 3,
%   contact N x 4), sampled at the same times. The estimate is what is being
%   judged here, so this metric reads it; the reference is ground truth.
%   Attitude error dth = Log(R_true R_est'), in W: roll-pitch = dth(1:2) after
%   rotating into the true heading frame, yaw = dth(3).
%   opts.skip (s, default 0.5): settling time left out of the RMS values.
%   r.t, r.dp N x 3, r.dv N x 3, r.dth N x 3 (heading frame: roll, pitch, yaw)
%   r.rmseVel (m/s), r.rmseRollPitch (rad), r.yawDrift (rad, |yaw err| at the
%   end), r.posDrift (|xy error| at the end / xy distance walked),
%   r.distance (m), r.contactDelay (s): median |estimated - true| switch
%   time over all touchdowns and liftoffs found (NaN if none).
arguments
    gt struct
    est struct
    opts.skip (1,1) double = 0.5
    opts.t (:,1) double = []
end
t = opts.t;
if isempty(t), t = gt.t; end
N = numel(t);
r.t = t;
r.dp = est.p_WB - gt.p_WB;
r.dv = est.v_WB - gt.v_WB;
r.dth = zeros(N, 3);
for k = 1:N
    Rt = quatR(gt.q_WB(k, :));
    Re = quatR(est.q_WB(k, :));
    th = logSO3(Rt * Re');
    yaw = atan2(Rt(2, 1), Rt(1, 1));
    Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];
    r.dth(k, :) = (Rz' * th)';
end
use = t >= t(1) + opts.skip;
r.rmseVel = sqrt(mean(sum(r.dv(use, :) .^ 2, 2)));
r.rmseRollPitch = sqrt(mean(sum(r.dth(use, 1:2) .^ 2, 2)));
r.yawDrift = abs(r.dth(end, 3));
r.distance = sum(sqrt(sum(diff(gt.p_WB(:, 1:2)) .^ 2, 2)));
r.posDrift = norm(r.dp(end, 1:2)) / max(r.distance, eps);
r.contactDelay = NaN;
if isfield(gt, 'contact') && isfield(est, 'contact')
    dl = [];
    for i = 1:size(gt.contact, 2)
        ct = find(diff(double(gt.contact(:, i))) ~= 0) + 1;
        ce = find(diff(double(est.contact(:, i))) ~= 0) + 1;
        for k = ct'
            same = ce(est.contact(ce, i) == gt.contact(k, i));
            if ~isempty(same)
                dl(end + 1) = min(abs(t(same) - t(k)));   %#ok<AGROW>
            end
        end
    end
    if ~isempty(dl), r.contactDelay = median(dl); end
end
end

function R = quatR(q)
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y);
     2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x);
     2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)];
end

function th = logSO3(R)
c = max(min((trace(R) - 1) / 2, 1), -1);
a = acos(c);
v = [R(3, 2) - R(2, 3); R(1, 3) - R(3, 1); R(2, 1) - R(1, 2)];
if a < 1e-8
    th = 0.5 * v;
else
    th = a / (2 * sin(a)) * v;
end
end