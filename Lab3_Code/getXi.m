function xi = getXi(g)
% GETXI  unnormalized twist [v; w] with g = expm(xi^)

R = g(1:3, 1:3);
p = g(1:3, 4);

a = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)] / 2;
c = max(-1, min(1, (trace(R) - 1) / 2));
th = atan2(norm(a), c);

if th < 1e-7
    w = a;
elseif pi - th < 1e-4
    B = ((R + R') / 2 - c * eye(3)) / (1 - c);
    [~, k] = max(diag(B));
    w = th * B(:, k) / norm(B(:, k));
    if w' * a < 0
        w = -w;
    end
else
    w = th / norm(a) * a;
end

if th < 1e-3
    A = 1/2 - th^2/24;
    C = 1/6 - th^2/120;
else
    A = 2 * (sin(th/2) / th)^2;
    C = (th - sin(th)) / th^3;
end

W = SKEW3(w);
V = eye(3) + A * W + C * W^2;
xi = [V \ p; w];
end
