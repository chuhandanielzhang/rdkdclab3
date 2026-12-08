clear; clc;

type = "ur5e";
rng(12);

maxJ = 0;
maxXi = 0;
for k = 1:30
    q = (2 * rand(6, 1) - 1) * pi;
    g = urFwdKin(q, type);
    J = urBodyJacobian(q, type);
    D = zeros(6);
    h = 1e-6;
    for i = 1:6
        e = zeros(6, 1);
        e(i) = h;
        M = FINV(g) * (urFwdKin(q + e, type) - urFwdKin(q - e, type)) / (2 * h);
        W = (M(1:3, 1:3) - M(1:3, 1:3)') / 2;
        D(:, i) = [M(1:3, 4); W(3, 2); W(1, 3); W(2, 1)];
    end
    maxJ = max(maxJ, norm(D - J));
    xi = getXi(g);
    maxXi = max(maxXi, norm(expm([SKEW3(xi(4:6)) xi(1:3); 0 0 0 0]) - g));
end
fprintf('Jacobian %.3e, getXi %.3e\n', maxJ, maxXi);

n = [-0.8; 0.5; 0.3] / norm([-0.8; 0.5; 0.3]);
for ang = [0 1e-12 1e-9 1e-7 1e-4 0.7 pi-1e-5 pi-1e-7 pi]
    g = [expm(SKEW3(n * ang)) [0.2; 0.1; -0.3]; 0 0 0 1];
    xi = getXi(g);
    fprintf('angle %.10g: %.3e\n', ang, norm(expm([SKEW3(xi(4:6)) xi(1:3); 0 0 0 0]) - g));
end

fprintf('sigmamin(I) = %g, invcond(I) = %g, detjac(diag(-1,1,..)) = %g\n', ...
    manipulability(eye(6), 'sigmamin'), manipulability(eye(6), 'invcond'), ...
    manipulability(diag([-1 1 1 1 1 1]), 'detjac'));
