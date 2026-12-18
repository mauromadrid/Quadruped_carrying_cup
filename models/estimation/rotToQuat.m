function q = rotToQuat(R)
%ROTTOQUAT Quaternion [w x y z] (w >= 0) of a rotation matrix (Shepperd).
%#codegen
% [w x y z] of a rotation matrix (Shepperd)
tr = trace(R);
q = zeros(4, 1);
if tr > 0
    sq = 2 * sqrt(tr + 1);
    q = [0.25 * sq; (R(3,2) - R(2,3)) / sq; (R(1,3) - R(3,1)) / sq; (R(2,1) - R(1,2)) / sq];
elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
    sq = 2 * sqrt(1 + R(1,1) - R(2,2) - R(3,3));
    q = [(R(3,2) - R(2,3)) / sq; 0.25 * sq; (R(1,2) + R(2,1)) / sq; (R(1,3) + R(3,1)) / sq];
elseif R(2,2) > R(3,3)
    sq = 2 * sqrt(1 + R(2,2) - R(1,1) - R(3,3));
    q = [(R(1,3) - R(3,1)) / sq; (R(1,2) + R(2,1)) / sq; 0.25 * sq; (R(2,3) + R(3,2)) / sq];
else
    sq = 2 * sqrt(1 + R(3,3) - R(1,1) - R(2,2));
    q = [(R(2,1) - R(1,2)) / sq; (R(1,3) + R(3,1)) / sq; (R(2,3) + R(3,2)) / sq; 0.25 * sq];
end
if q(1) < 0
    q = -q;
end
q = q / norm(q);
end
