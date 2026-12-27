function r = stairGeometry(stairs, env)
%STAIRGEOMETRY SCN-05 stair model error against the true stair geometry.
%   r = metrics.stairGeometry(stairs, env): stairs a StairModelBus struct,
%   env the true geometry (envGeometry / plantRun(...).env). Each riser of
%   the model is matched to the true riser whose top height is closest to
%   the model's (a robot higher up may see only the upper risers).
%   Errors per riser found:
%     riser   |estimated - true| riser height
%     tread   |estimated - true| tread depth (risers with a next riser found)
%     nosing  distance from each end of the nosing line to the true nosing
%             edge (the riser's top edge), in the vertical plane along the
%             stair: hypot(along-stair error, height error)
%   r.riserErr, r.treadErr, r.nosingErr (vectors), r.maxRiser, r.maxTread,
%   r.maxNosing, r.n (risers compared), r.pass.must (<= 2 / 3 / 3 cm),
%   r.pass.should (<= 1 / 1.5 / 1.5 cm). No riser found: r.n = 0, both false.
arguments
    stairs (1,1) struct
    env (1,1) struct
end
nT = env.n_steps;
top = env.top(2:nT + 1);
xr = env.x0(2:nT + 1);                         % riser front faces = nosing x
hTrue = diff([0; top(:)]);
dTrue = diff(xr(:));
n = min(double(stairs.n_steps), nT);
r.n = n;
r.riserErr = zeros(n, 1); r.treadErr = zeros(0, 1); r.nosingErr = zeros(n, 1);
zTop = stairs.landing_z(1) + cumsum(stairs.riser_h(1:n));
j = zeros(n, 1);
for k = 1:n
    [~, j(k)] = min(abs(top(:) - zTop(k)));
end
for k = 1:n
    jk = j(k);
    r.riserErr(k) = abs(stairs.riser_h(k) - hTrue(jk));
    if k < n && jk < nT
        r.treadErr(end + 1, 1) = abs(stairs.tread_d(k) - dTrue(jk));
    end
    e = 0;
    for side = 1:2
        p = stairs.nosing(:, side, k);
        e = max(e, hypot(p(1) - xr(jk), p(3) - top(jk)));
    end
    r.nosingErr(k) = e;
end
r.maxRiser = maxOr(r.riserErr);
r.maxTread = maxOr(r.treadErr);
r.maxNosing = maxOr(r.nosingErr);
ok = n > 0 && stairs.detected;
r.pass.must = ok && r.maxRiser <= 0.02 && r.maxTread <= 0.03 && r.maxNosing <= 0.03;
r.pass.should = ok && r.maxRiser <= 0.01 && r.maxTread <= 0.015 && r.maxNosing <= 0.015;
end

function m = maxOr(x)
if isempty(x), m = NaN; else, m = max(x); end
end
