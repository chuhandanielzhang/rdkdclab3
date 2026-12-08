function xi = getXi(g)
% GETXI  unnormalized twist [v; w] with g = expm(xi^)
% g:  4x4 homogeneous transform
% xi: 6x1 twist [v; w], already multiplied by theta

R = g(1:3, 1:3);
p = g(1:3, 4);

% rotation angle (atan2 keeps accuracy near 0 and pi)
a = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)] / 2;
c = max(-1, min(1, (trace(R) - 1) / 2));
th = atan2(norm(a), c);

% rotation vector w = theta * axis
if th < 1e-7
    w = a;                        % almost no rotation
elseif pi - th < 1e-4
    % near pi: sin(th) ~ 0, take the axis from the symmetric part of R
    B = ((R + R') / 2 - c * eye(3)) / (1 - c);
    [~, k] = max(diag(B));
    w = th * B(:, k) / norm(B(:, k));
    if w' * a < 0
        w = -w;
    end
else
    w = th / norm(a) * a;
end

% coefficients of V, series form for small angles
if th < 1e-3
    A = 1/2 - th^2/24;
    C = 1/6 - th^2/120;
else
    A = 2 * (sin(th/2) / th)^2;
    C = (th - sin(th)) / th^3;
end

% p = V * v, solve for v
W = SKEW3(w);
V = eye(3) + A * W + C * W^2;
xi = [V \ p; w];
end
