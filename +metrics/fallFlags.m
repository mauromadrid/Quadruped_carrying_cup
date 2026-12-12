function flags = fallFlags(q_WB, z_base, terrain, nonfoot, slope, lim)
%FALLFLAGS Fall test of requirements 1.5, per sample (N rows).
%   flags = metrics.fallFlags(q_WB, z_base, terrain, nonfoot, slope, lim)
%   q_WB [N x 4] base quaternion (w x y z), z_base [N x 1], terrain [N x 1]
%   ground height under the robot, nonfoot [N x 1] logical, slope (rad) of
%   the stair flight, lim = [max_roll, max_pitch_from_slope, min_height].
%   flags [N x 4] = [nonfoot_contact, roll, pitch, height].
%   Shared by metrics.runOutcome and the plant's stop-on-fall check, so a
%   run stops exactly when the scoring calls it a fall.
%#codegen
q = q_WB ./ sqrt(sum(q_WB .^ 2, 2));
w = q(:, 1); x = q(:, 2); y = q(:, 3); z = q(:, 4);
roll = atan2(2 * (w .* x + y .* z), 1 - 2 * (x .^ 2 + y .^ 2));
pitch = asin(max(-1, min(1, 2 * (w .* y - z .* x))));
pitchExcess = max(abs(pitch) - abs(slope), 0);
flags = [logical(nonfoot(:)), abs(roll) > lim(1), pitchExcess > lim(2), ...
         (z_base(:) - terrain(:)) < lim(3)];
end