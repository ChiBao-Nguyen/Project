function [handle_robot, handle_waypoint] = AnimateModel(theta_A, theta_B, robot_config)    
    pos_joint1 = linspace(theta_A(1), theta_B(1), 100);
    pos_joint2 = linspace(theta_A(2), theta_B(2), 100);
    pos_joint3 = linspace(theta_A(3), theta_B(3), 100);
    pos_joint4 = linspace(theta_A(4), theta_B(4), 100);

    % pos_joint = ForwardKinematics(0, 0, 0, 0, robot_config);

    [pos_joint, A_5_0] = ForwardKinematics(pos_joint1(1), pos_joint2(1), pos_joint3(1), pos_joint4(1), robot_config);
    scale = 0.05;
    vecorg = pos_joint(6, :);
    vecx = A_5_0(1:3, 1)' * scale;
    vecy = A_5_0(1:3, 2)' * scale;
    vecz = A_5_0(1:3, 3)' * scale;

    handle_vecx = quiver3(robot_config.UIAxes, vecorg(1), vecorg(2), vecorg(3), vecx(1), vecx(2), vecx(3), 'r', 'LineWidth', 2);
    handle_vecy = quiver3(robot_config.UIAxes, vecorg(1), vecorg(2), vecorg(3), vecy(1), vecy(2), vecy(3), 'r', 'LineWidth', 2);
    handle_vecz = quiver3(robot_config.UIAxes, vecorg(1), vecorg(2), vecorg(3), vecz(1), vecz(2), vecz(3), 'r', 'LineWidth', 2);
    handle_vec = [handle_vecx, handle_vecy, handle_vecz];

    x_data = pos_joint(:, 1);
    y_data = pos_joint(:, 2);
    z_data = pos_joint(:, 3);
    pos = zeros(3, 100);
    pos(:, 1) = pos_joint(6, :);

    handle_robot = plot3(robot_config.UIAxes, x_data, y_data, z_data, 'o-b', 'LineWidth', 6, 'MarkerSize', 8); 
    handle_waypoint = plot3(robot_config.UIAxes, pos(1,1), pos(2,1), pos(3,1), '-');

    for i = 2 : 100
        [pos_joint, A_5_0] = ForwardKinematics(pos_joint1(i), pos_joint2(i), pos_joint3(i), pos_joint4(i), robot_config);

        x_data = pos_joint(:, 1);
        y_data = pos_joint(:, 2);
        z_data = pos_joint(:, 3);
        pos(:, i) = pos_joint(6, :);

        set(handle_waypoint, 'XData', pos(1,1:i), 'YData', pos(2,1:i), 'ZData', pos(3,1:i));
        set(handle_robot, 'XData', x_data, 'YData', y_data, 'ZData', z_data);
        drawnow;
        pause(0.005);
    end
end