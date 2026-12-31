function T = robotTrunk(ax)
%ROBOTTRUNK Copy of the trunk mesh that follows the base.
% The floating tree carries the trunk's mass but not its mesh: copy the trunk
% patches of the fixed tree (those that stay put when the joints move) into a
% transform that follows the base.
rb = b2z1Tree('fixed'); rb.DataFormat = 'column';
f = figure('Visible', 'off'); a = axes(f);
q0 = homeConfiguration(rb);
show(rb, q0, 'Parent', a, 'Frames', 'off', 'PreservePlot', false);
p0 = findall(a, 'Type', 'patch'); v0 = arrayfun(@(h) mean(h.Vertices, 1), p0, 'UniformOutput', false);
show(rb, q0 + 0.3, 'Parent', a, 'Frames', 'off', 'PreservePlot', false);
p1 = findall(a, 'Type', 'patch'); v1 = arrayfun(@(h) mean(h.Vertices, 1), p1, 'UniformOutput', false);
T = hgtransform('Parent', ax);
for i = 1:min(numel(p0), numel(p1))
    if norm(v0{i} - v1{i}) < 1e-9
        copyobj(p1(i), T);
    end
end
close(f);
end
