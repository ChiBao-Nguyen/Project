function WorkSpace_Scatter = WorkSpace(robot_config)
    joint_limit_1 = linspace(-2*pi, 2*pi, 10);
    joint_limit_2 = linspace(-2*pi, 2*pi, 10);
    joint_limit_3 = linspace(-2*pi, 2*pi, 10);
    joint_limit_4 = linspace(-2*pi, 2*pi, 10);
    
    points = [];
    
    for theta1 = joint_limit_1
        for theta2 = joint_limit_2
            for theta3 = joint_limit_3
                for theta4 = joint_limit_4
                    pos_joint = ForwardKinematics(theta1, theta2, theta3, theta4, robot_config);
                    p = [pos_joint(6,1), pos_joint(6,2), pos_joint(6,3)];
                    points = [points; p];
                end
            end
        end
    end
    
    WorkSpace_Scatter = scatter3(robot_config.UIAxes, points(:, 1), points(:, 2), points(:, 3), 8, 'filled');
end