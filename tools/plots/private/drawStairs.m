function drawStairs(ax, E)
%DRAWSTAIRS True stairs (envGeometry) into an axes.
drawBox(ax, [E.pos(1, 1:2) -0.02], [E.size(1, 1:2) 0.04], [0.90 0.91 0.93]);
for b = 2:E.n_steps + 1
    drawBox(ax, E.pos(b, :), E.size(b, :), [0.80 0.82 0.85] - 0.02 * mod(b, 2));
end
end
