function drawBox(ax, c, s, col)
%DRAWBOX Box with centre c, size s and colour col into an axes.
v = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] / 2 .* s + c;
patch('Parent', ax, 'Vertices', v, 'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
    'FaceColor', col, 'EdgeColor', [0.45 0.48 0.52], 'FaceLighting', 'flat');
end
