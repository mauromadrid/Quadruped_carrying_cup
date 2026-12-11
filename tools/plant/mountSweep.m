function R = mountSweep(opts)
%MOUNTSWEEP Static-stability sweep for the Z1 mount position on the B2 top plate.
%   R = mountSweep() evaluates the worst case agreed for the arm mount
%   (robot-model-options.md section 5, decisions 2026-12-06):
%     descending ENV-S17: body pitched nose-down by the stair slope, legs
%       re-posed so each foot stays under its hip in the world (what a stair
%       controller does), so the trunk CoM height shifts it forward;
%     three-leg support with one FRONT leg lifted (worst of FR/FL), and the
%       body shifted, as a crawl gait does, so that the robot CoM with the arm
%       STOWED and no payload sits on the support triangle's incentre;
%     then the arm fully extended forward with the payload at the TCP.
%   The margin is the signed distance from the resulting CoM (projected
%   along gravity) to the nearest triangle edge: positive = still inside.
%   So it measures how much of the crawl gait's stability budget the arm and
%   payload use up. Also reported: TCP reach ahead of the front feet.
arguments
    opts.MountX (1,:) double = -0.15:0.025:0.35
    opts.MountZ (1,1) double = 0.088
    opts.Payload (1,:) double = [0.5 2.0]                 % kg: design, Z1 rating
    opts.Slope (1,1) double = atan(0.17 / 0.28)           % ENV-S17
    opts.Plot (1,1) logical = true
end
p = defaultParams();
rbt = b2z1Tree('fixed');
[~, idx] = b2z1JointMap(rbt);
mountBody = rbt.getBody('link00');
q0 = homeConfiguration(rbt);
q0(idx) = p.robot.q_stand;
qStow = q0;                                   % arm folded (all arm joints 0)
Rw = axang2rotm([0 1 0 opts.Slope]);          % nose-down pitch
feet = {'FR_foot', 'FL_foot', 'RR_foot', 'RL_foot'};
hips = {'FR_hip', 'FL_hip', 'RR_hip', 'RL_hip'};

rows = {};
for x = opts.MountX
    setMount(mountBody, [x 0 opts.MountZ]);
    qFwd = q0;
    qFwd(idx(13:18)) = armForward(rbt, q0, idx);

    % Feet in world: under the hips, at the stand pose's lateral offset.
    pf = zeros(2, 4);
    for f = 1:4
        Th = getTransform(rbt, q0, hips{f});
        Tf = getTransform(rbt, q0, feet{f});
        hw = Rw * Th(1:3, 4);
        pf(:, f) = [hw(1); hw(2) + (Tf(2, 4) - Th(2, 4))];
    end
    Tt = getTransform(rbt, qFwd, 'gripperStator');
    pTcp = Rw * (Tt(1:3, 4) + Tt(1:3, 1:3) * p.robot.tcp_offset(:));
    [m0, c0] = massAndCom(rbt, qStow);
    [m1, c1] = massAndCom(rbt, qFwd);
    c0 = Rw * c0; c1 = Rw * c1;
    for m = opts.Payload
        c = (m1 * c1 + m * pTcp) / (m1 + m);
        marg = inf;
        for lifted = 1:2
            tri = pf(:, setdiff(1:4, lifted));
            shift = incentre(tri) - c0(1:2);   % crawl body shift
            marg = min(marg, triMargin(c(1:2) + shift, tri));
        end
        rows(end+1, :) = {x, m, marg, inradius(pf(:, [2 3 4])), pTcp(1) - max(pf(1, 1:2))}; %#ok<AGROW>
    end
end
setMount(mountBody, p.robot.arm_mount_xyz);
R = cell2table(rows, 'VariableNames', {'mount_x', 'payload', 'margin', 'budget', 'reach_ahead'});
if opts.Plot
    figure('Name', 'Arm mount sweep');
    tiledlayout(1, 2);
    nexttile; hold on; grid on;
    for m = opts.Payload
        s = R(R.payload == m, :);
        plot(s.mount_x, 100 * s.margin, '-o', 'DisplayName', sprintf('%.1f kg', m));
    end
    yline(100 * R.budget(1), 'k--', 'arm stowed', 'HandleVisibility', 'off');
    yline(0, 'k-', 'HandleVisibility', 'off');
    xlabel('mount x in base\_link (m)'); ylabel('stability margin (cm)');
    title('Descending S17, 3-leg support, arm forward'); legend show;
    nexttile; grid on;
    s = R(R.payload == opts.Payload(1), :);
    plot(s.mount_x, 100 * s.reach_ahead, '-o');
    xlabel('mount x in base\_link (m)'); ylabel('TCP ahead of front feet (cm)');
    title('Reach');
end
end

function setMount(body, xyz)
% The mount is the fixed joint of link00 (arm_mount): only its translation changes.
body.Joint.setFixedTransform(trvec2tform(xyz));
end

function qa = armForward(rbt, q, idx)
% Arm stretched forward: grid search for the TCP furthest forward while the
% gripper stays above the trunk bottom (worst case for the CoM).
best = -inf; qa = zeros(6, 1);
for j2 = linspace(0, 2.9, 25)
    for j3 = linspace(-2.8, 0, 25)
        qq = q;
        qq(idx(13:18)) = [0 j2 j3 0 0 0];
        T = getTransform(rbt, qq, 'gripperStator');
        if T(1, 4) > best && T(3, 4) > -0.05
            best = T(1, 4);
            qa = [0 j2 j3 0 0 0]';
        end
    end
end
end

function [m, c] = massAndCom(rbt, q)
% Fixed-base tree: base_link is not a body in rbt, add the trunk from the URDF.
mb = 35.86; cb = [0.000458; 0.005261; 0.000665];
m = mb; s = mb * cb;
for k = 1:rbt.NumBodies
    b = rbt.Bodies{k};
    if b.Mass <= 0, continue, end
    T = getTransform(rbt, q, b.Name);
    s = s + b.Mass * (T(1:3, 4) + T(1:3, 1:3) * b.CenterOfMass(:));
    m = m + b.Mass;
end
c = s / m;
end

function c = incentre(tri)
a = norm(tri(:, 2) - tri(:, 3)); b = norm(tri(:, 1) - tri(:, 3)); cc = norm(tri(:, 1) - tri(:, 2));
c = (a * tri(:, 1) + b * tri(:, 2) + cc * tri(:, 3)) / (a + b + cc);
end

function r = inradius(tri)
r = triMargin(incentre(tri), tri);
end

function d = triMargin(pt, tri)
% Signed distance from pt to the triangle's nearest edge (positive inside).
c = mean(tri, 2);
d = inf;
for e = 1:3
    a = tri(:, e); b = tri(:, mod(e, 3) + 1);
    n = [b(2) - a(2); a(1) - b(1)];
    n = n / norm(n);
    if dot(n, c - a) < 0, n = -n; end
    d = min(d, dot(n, pt(:) - a));
end
end
