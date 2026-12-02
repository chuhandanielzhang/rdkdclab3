clear; clc;

syms q1 q2 q3 q4 q5 q6 real
syms a2 a3 d1 d4 d5 d6 real
q = [q1; q2; q3; q4; q5; q6];
ez = [0; 0; 1];
Rx = @(t) [1 0 0; 0 cos(t) -sin(t); 0 sin(t) cos(t)];
Rz = @(t) [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1];
hat = @(w) [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
rev = @(w, r) [-cross(w, r); w];
Adinv = @(R, p) [R.', -R.' * hat(p); zeros(3), R.'];

a = [0, a2, a3, 0, 0, 0];
d = [d1, 0, 0, d4, d5, d6];
alpha = [sym(pi)/2, 0, 0, sym(pi)/2, -sym(pi)/2, 0];

T = sym(eye(4));
Js = sym(zeros(6));
for i = 1:6
    Js(:, i) = rev(T(1:3, 1:3) * ez, T(1:3, 4));
    A = [Rz(q(i)) * Rx(alpha(i)), [a(i)*cos(q(i)); a(i)*sin(q(i)); d(i)]; 0 0 0 1];
    T = T * A;
end

G = [Rz(sym(pi)), zeros(3, 1); 0 0 0 1];
gst = simplify(G * T);
Js = simplify([G(1:3, 1:3), zeros(3); zeros(3), G(1:3, 1:3)] * Js);
Jb = simplify(Adinv(gst(1:3, 1:3), gst(1:3, 4)) * Js);

gst0 = simplify(subs(gst, q, zeros(6, 1)))
xi = simplify(subs(Js, q, zeros(6, 1)))
Rst = gst(1:3, 1:3)
pst = gst(1:3, 4)
Jb

val = [-0.425 -0.3922 0.1625 0.1333 0.0997 0.0996];
gst0_ur5e = double(subs(gst0, [a2 a3 d1 d4 d5 d6], val))
