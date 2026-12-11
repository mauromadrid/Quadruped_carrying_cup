function [names, idx] = b2z1JointMap(rbt)
%B2Z1JOINTMAP Contract joint order (interface contracts 1.3) and its index in rbt.
%   names: the 18 actuated joints, FR, FL, RR, RL (hip, thigh, calf), then
%   Z1 joint1..joint6. idx(k) = position of names{k} in rbt's configuration
%   vector (only when rbt is given). The gripper is separate.
legs = {'FR', 'FL', 'RR', 'RL'};
parts = {'hip', 'thigh', 'calf'};
names = cell(1, 18);
k = 0;
for l = 1:4
    for p = 1:3
        k = k + 1;
        names{k} = sprintf('%s_%s_joint', legs{l}, parts{p});
    end
end
for j = 1:6
    names{12 + j} = sprintf('joint%d', j);
end
idx = [];
if nargin > 0
    cfgNames = {};
    for b = 1:rbt.NumBodies
        jt = rbt.Bodies{b}.Joint;
        if ~strcmp(jt.Type, 'fixed')
            if strcmp(jt.Type, 'floating')
                cfgNames = [cfgNames, repmat({jt.Name}, 1, 7)]; %#ok<AGROW>
            else
                cfgNames = [cfgNames, {jt.Name}]; %#ok<AGROW>
            end
        end
    end
    idx = cellfun(@(n) find(strcmp(cfgNames, n), 1), names);
end
end
