function xi = getXi(g)
% GETXI  unnormalized twist [v; w] with g = expm(xi^)

R = g(1:3, 1:3);
p = g(1:3, 4);

th = acos(max(-1, min(1, (trace(R) - 1) / 2)));

if th < 1e-10
    xi = [p; 0; 0; 0];
    return;
end

if pi - th < 1e-6
    B = (R + eye(3)) / 2;
    [~, k] = max(diag(B));
    w = B(:, k) / sqrt(B(k, k));
    w = w / norm(w);
else
    w = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)] / (2 * sin(th));
end

A = (eye(3) - R) * SKEW3(w) + w * w' * th;
v = A \ p;

xi = [v; w] * th;
end
