% LAB3  tests (a)-(e) for Lab 3, UR5e simulation
% run first: ros2 launch rdkdc ur5e_simulation.launch.py

clear; clc; close all;

type = "ur5e";

% connect to robot and TF
ur = ur5_interface();
tf_frame.get_tf_tree();
tf_frame.get_tf_pub();
pause(2);

try
    % (a) frame at urFwdKin(q) should sit on tool0
    fprintf('(a) urFwdKin\n');
    qa = [0.3 -1.2 1.0 -1.4 -1.5 0.4;
          -0.6 -1.8 -1.2 -0.5 1.2 -0.8]';
    fwdKinToolFrame = tf_frame('base_link', 'fwdKinToolFrame', eye(4));
    pause(0.5);
    for i = 1:2
        g = urFwdKin(qa(:, i), type);
        fwdKinToolFrame.move_frame('base_link', g);
        ur.move_joints(qa(:, i), 15);
        pause(16);
        gReal = ur.get_current_transformation('base_link', 'tool0');
        disp(g);
        disp(gReal);
        fprintf('norm(g - gReal) = %.3e\n', norm(g - gReal));
        pause(15);    % time for a screenshot
    end
    fwdKinToolFrame.disappear();

    % (b) compare J with a central-difference Jacobian
    fprintf('\n(b) urBodyJacobian\n');
    qb = [0.4; -1.1; 0.9; -1.3; 1.1; 0.7];
    J = urBodyJacobian(qb, type);
    ginv = FINV(urFwdKin(qb, type));
    e = 1e-6;
    Japprox = zeros(6, 6);
    for i = 1:6
        ei = zeros(6, 1);
        ei(i) = 1;
        dg = (urFwdKin(qb + e * ei, type) - urFwdKin(qb - e * ei, type)) / (2 * e);
        M = ginv * dg;
        W = (M(1:3, 1:3) - M(1:3, 1:3)') / 2;    % skew part
        Japprox(:, i) = [M(1:3, 4); W(3, 2); W(1, 3); W(2, 1)];
    end
    fprintf('norm(Japprox - J) = %.3e\n', norm(Japprox - J));

    % (c) sweep theta3 through the elbow singularity (theta3 = 0)
    fprintf('\n(c) manipulability\n');
    qc = [0; -pi/4; 0; -pi/2; pi/2; 0];
    th3 = linspace(-pi/4, pi/4, 201);
    names = {'sigmamin', 'detjac', 'invcond'};
    mu = zeros(3, numel(th3));
    for k = 1:numel(th3)
        q = qc;
        q(3) = th3(k);
        Jk = urBodyJacobian(q, type);
        for m = 1:3
            mu(m, k) = manipulability(Jk, names{m});
        end
    end
    figure;
    for m = 1:3
        subplot(3, 1, m);
        plot(th3, mu(m, :), 'LineWidth', 1.5);
        grid on;
        xlabel('\theta_3 (rad)');
        ylabel(names{m});
    end
    saveas(gcf, 'lab3_c.png');

    % (d) expm(getXi(g)) should equal g
    fprintf('\n(d) getXi\n');
    gd = {expm([SKEW3([0.3; -0.7; 1.2]) [0.2; -0.5; 0.8]; 0 0 0 0]), ...
          urFwdKin(qb, type), ...
          [eye(3) [0.4; 0.1; -0.3]; 0 0 0 1], ...
          [1 0 0 0.1; 0 -1 0 0.2; 0 0 -1 0.3; 0 0 0 1]};
    % small angles and angles near pi
    n = [-0.8; 0.5; 0.3] / norm([-0.8; 0.5; 0.3]);
    for ang = [1e-9 1e-7 pi-1e-7 pi]
        gd{end+1} = [expm(SKEW3(n * ang)) [0.2; 0.1; -0.3]; 0 0 0 1];
    end
    for i = 1:numel(gd)
        xi = getXi(gd{i});
        fprintf('norm(expm(xi^) - g) = %.3e\n', norm(expm([SKEW3(xi(4:6)) xi(1:3); 0 0 0 0]) - gd{i}));
    end

    % (e) resolved-rate control
    fprintf('\n(e) urRRcontrol\n');
    K = 1;
    q_start = [0; -1.4; 1.4; -1.6; -1.57; 0];
    q_goal = [0.5; -1.1; 1.0; -1.5; -1.2; 0.4];
    gdesired = urFwdKin(q_goal, type);
    goalFrame = tf_frame('base_link', 'goalFrame', gdesired);
    % test 1: normal goal, should converge
    ur.move_joints(q_start, 15);
    pause(16);
    [finalerr1, hist1] = urRRcontrol(gdesired, K, ur, type);
    fprintf('finalerr = %g cm\n', finalerr1);
    pause(15);

    % test 2: start next to the elbow singularity, should return -1
    q_sing = [0; -pi/4; 0.005; -pi/2; pi/2; 0];
    ur.move_joints(q_sing, 15);
    pause(16);
    finalerr2 = urRRcontrol(gdesired, K, ur, type);
    fprintf('finalerr = %g\n', finalerr2);

    % convergence of test 1
    figure;
    subplot(3, 1, 1);
    plot(0:size(hist1, 1)-1, hist1(:, 1), 'LineWidth', 1.5);
    yline(0.002, '--');
    grid on;
    ylabel('||v|| (m)');
    subplot(3, 1, 2);
    plot(0:size(hist1, 1)-1, hist1(:, 2), 'LineWidth', 1.5);
    yline(0.01, '--');
    grid on;
    ylabel('||w|| (rad)');
    subplot(3, 1, 3);
    plot(0:size(hist1, 1)-1, hist1(:, 3), 'LineWidth', 1.5);
    yline(0.01, '--');
    grid on;
    ylabel('\sigma_{min}');
    xlabel('iteration');
    saveas(gcf, 'lab3_e.png');

    % back home
    ur.move_joints(ur.home, 15);
    pause(16);
    goalFrame.disappear();
catch ME
    % close the ROS connection on error
    clear ur
    rethrow(ME);
end
