% lab1_1.m
% Task 1: move UR5e through 4 joint configs in RViz
% run first: ros2 launch rdkdc ur5e_simulation.launch.py

clear; clc;

% interface folder
addpath('~/rdkdc_ws/src/rdkdc/ur5e_interface');

try
    % connect to robot
    ur5e = ur5_interface();
    pause(2); % wait for connection

    q0 = ur5e.home; % home pose

    % 4 goal configs [rad]
    q1 = [ 0.5; -pi/2;  0.0; -pi/2; 0.0; 0.0];
    q2 = [ 0.5; -1.2;   0.8; -pi/2; 0.0; 0.0];
    q3 = [-0.5; -1.2;   0.8; -1.2;  0.6; 0.0];
    q4 = [-0.5; -1.8;   1.2; -1.0;  0.6; 0.8];

    % go through all, then back home
    qs = [q1 q2 q3 q4 q0];
    t = 8; % time per move [s]

    % start from home
    disp('Go home');
    ur5e.move_joints(q0, t);
    pause(t);

    for i = 1:size(qs, 2)
        fprintf('Move to goal %d\n', i);
        ur5e.move_joints(qs(:, i), t);
        pause(t); % wait until arrive

        % check joints
        q = ur5e.get_current_joints();
        fprintf('goal:    %s\n', mat2str(qs(:, i)', 3));
        fprintf('current: %s\n', mat2str(q', 3));
    end

    disp('Done');

catch err
    % show error
    disp('Error:');
    disp(err.message);
end

% clean up ros
clear ur5e;
