function gst = urFwdKin(q, type)
% URFWDKIN  UR5/UR5e forward kinematics, tool0 in base_link
% q:    6x1 joint angles (rad), same as ur.move_joints
% type: "ur5" or "ur5e" (link lengths below are UR5e)
% gst:  4x4 pose of tool0 in base_link

% link lengths L0..L5 (m), handout Fig. 2
L = [0.1625 0.425 0.3922 0.1333 0.0997 0.0996];
% L = [0.089159 0.425 0.39225 0.10915 0.09465 0.0823];

% joint axes w and points p on each axis at q = 0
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

% tool0 pose at q = 0 (arm along +x)
gst0 = [-1 0 0 L(2)+L(3);
         0 0 1 L(4)+L(6);
         0 1 0 L(1)-L(5);
         0 0 0 1];

% product of exponentials
gst = eye(4);
for i = 1:6
    v = -cross(w(:, i), p(:, i));
    gst = gst * expm([SKEW3(w(:, i)) v; 0 0 0 0] * q(i));
end
gst = gst * gst0;
end
