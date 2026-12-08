function J = urBodyJacobian(q, type)
% URBODYJACOBIAN  UR5/UR5e body Jacobian, columns [v; w]
% q:    6x1 joint angles (rad)
% type: "ur5" or "ur5e" (link lengths below are UR5e)
% J:    6x6 body Jacobian

% same parameters as urFwdKin
L = [0.1625 0.425 0.3922 0.1333 0.0997 0.0996];
% L = [0.089159 0.425 0.39225 0.10915 0.09465 0.0823];

w = [0 0 1;
     0 1 0;
     0 1 0;
     0 1 0;
     0 0 -1;
     0 1 0]';
p = [0          0     0;
     0          0     L(1);
     L(2)       0     L(1);
     L(2)+L(3)  0     L(1);
     L(2)+L(3)  L(4)  L(1);
     L(2)+L(3)  L(4)  L(1)-L(5)]';
gst0 = [-1 0 0 L(2)+L(3);
         0 0 1 L(4)+L(6);
         0 1 0 L(1)-L(5);
         0 0 0 1];

% column i = Ad^-1(exp(xi_i q_i) ... exp(xi_6 q_6) gst0) * xi_i
J = zeros(6, 6);
g = gst0;
for i = 6:-1:1
    xi = [-cross(w(:, i), p(:, i)); w(:, i)];
    g = expm([SKEW3(xi(4:6)) xi(1:3); 0 0 0 0] * q(i)) * g;
    R = g(1:3, 1:3);
    t = g(1:3, 4);
    J(:, i) = [R' -R' * SKEW3(t); zeros(3) R'] * xi;
end
end
