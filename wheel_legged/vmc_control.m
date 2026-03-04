function tau = vmc_controller(theta, l1, l2, F_virtual)
    % theta: [theta1; theta2] (弧度)
    % l1, l2: 连杆长度 (米)
    % F_virtual: [Fx; Fz] (牛顿，通常 Fz 是正值向上支撑)

    t1 = theta(1);
    t2 = theta(2);

    % 雅可比矩阵元素计算
    j11 = l1 * cos(t1) + l2 * cos(t1 + t2);
    j12 = l2 * cos(t1 + t2);
    j21 = -l1 * sin(t1) - l2 * sin(t1 + t2);
    j22 = -l2 * sin(t1 + t2);

    % 组装雅可比矩阵
    J = [j11, j12; j21, j22];

    % 虚功原理映射: tau = J' * F
    % 注意：这里的力 F 方向定义很重要。
    % 如果 F 是“地面作用于脚的力”，公式通常直接用 J'。
    tau = J' * F_virtual;
end