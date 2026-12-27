function R = expSO3(th)
%EXPSO3 Rotation matrix of a rotation vector (Rodrigues).
%#codegen
a = norm(th);
if a < 1e-9
    R = eye(3) + skew(th);
else
    k = th / a;
    K = skew(k);
    R = eye(3) + sin(a) * K + (1 - cos(a)) * (K * K);
end
end
