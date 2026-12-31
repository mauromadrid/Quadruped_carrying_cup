function [names, idx] = treeJointIndex(rb)
%TREEJOINTINDEX Configuration index of each contract joint (b2z1JointMap order) in the floating tree.
names = b2z1JointMap();
jn = {}; pos = []; n = 0;
for b = 1:rb.NumBodies
    J = rb.Bodies{b}.Joint;
    switch J.Type
        case 'fixed', continue
        case 'floating', n = n + 7;
        otherwise, n = n + 1; jn{end + 1} = J.Name; pos(end + 1) = n; %#ok<AGROW>
    end
end
idx = zeros(numel(names), 1);
for j = 1:numel(names)
    m = find(strcmp(jn, names{j}));
    if ~isempty(m), idx(j) = pos(m); end
end
idx = idx(idx > 0);
end
