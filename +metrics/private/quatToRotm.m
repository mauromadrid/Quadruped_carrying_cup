function R = quatToRotm(q)
%QUATTOROTM Rotation matrices from unit quaternions [w x y z] (N x 4 -> 3 x 3 x N).
%   Hamilton convention, R rotates vectors from the body frame to W
%   (interface contracts section 1.2).
q = q ./ vecnorm(q, 2, 2);
w = q(:, 1); x = q(:, 2); y = q(:, 3); z = q(:, 4);
n = size(q, 1);
R = zeros(3, 3, n);
R(1, 1, :) = 1 - 2 * (y.^2 + z.^2);
R(1, 2, :) = 2 * (x .* y - w .* z);
R(1, 3, :) = 2 * (x .* z + w .* y);
R(2, 1, :) = 2 * (x .* y + w .* z);
R(2, 2, :) = 1 - 2 * (x.^2 + z.^2);
R(2, 3, :) = 2 * (y .* z - w .* x);
R(3, 1, :) = 2 * (x .* z - w .* y);
R(3, 2, :) = 2 * (y .* z + w .* x);
R(3, 3, :) = 1 - 2 * (x.^2 + y.^2);
end
