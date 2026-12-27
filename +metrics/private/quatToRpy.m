function rpy = quatToRpy(q)
%QUATTORPY ZYX intrinsic Euler angles [roll pitch yaw] from quaternions [w x y z] (N x 4 -> N x 3).
q = q ./ vecnorm(q, 2, 2);
w = q(:, 1); x = q(:, 2); y = q(:, 3); z = q(:, 4);
roll = atan2(2 * (w .* x + y .* z), 1 - 2 * (x.^2 + y.^2));
pitch = asin(max(-1, min(1, 2 * (w .* y - z .* x))));
yaw = atan2(2 * (w .* z + x .* y), 1 - 2 * (y.^2 + z.^2));
rpy = [roll pitch yaw];
end
