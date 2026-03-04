% 理论推导部署LQR
clear; clc;

%% 1. 物理参数 (Physical Parameters)g = 9.8;
robot.L1 = 0.25;
robot.L2 = 0.2;
robot.r = 0.08;
robot.width = 0.4; % 两腿间隔

robot.Mb = 10.0;
robot.Mw = 0.6;
robot.Ib = 0.8;
robot.IW = 0.005;

%% 2. 初始状态与运动学 (Initialization & Kinematics)robot.H0 = 0.40;
cos_val = (0^2 + robot.H0^2 - robot.L1^2 - robot.L2^2) / (2*robot.L1*robot.L2);
theta2_init = -acos(cos_val);
%theta1
psi = atan2(robot.L2*sin(theta2_init), robot.L1 + robot.L2*cos(theta2_init));
theta1_init = atan2(0, robot.H0) - psi;

robot.init_q = [theta1_init; theta2_init];

%% 3. 平衡控制器设计 (LQR Design)M_total = robot.Mb + 2*robot.Mw;       % 总平动质量
I_total = robot.Ib + robot.Mb * robot.H0^2; % 总转动惯量 (绕轮轴)
Q_term  = robot.Mb * robot.H0;         % 耦合矩
Det = I_total * M_total - Q_term^2;    % 行列式

% 填充 A 矩阵
a21 = (M_total * robot.Mb * g * robot.H0) / Det;
a41 = -(Q_term * robot.Mb * g * robot.H0) / Det;

A = [0, 1, 0, 0;
     a21, 0, 0, 0;
     0, 0, 0, 1;
     a41, 0, 0, 0];

% 填充 B 矩阵
b21 = -(M_total + Q_term/robot.r) / Det;
b41 = (I_total/robot.r + Q_term) / Det;

B = [0; b21; 0; b41];

% 4) LQR 权重配置 (Tuning)
% Q: 状态惩罚 [倾角, 角速度, 位移, 线速度]
Q_lqr = diag([200, 1, 100, 1]); 
% R: 输入惩罚
R_lqr = 1;

% 5) 计算增益 K
K_lqr = lqr(A, B, Q_lqr, R_lqr);

% 因为模型是左右对称的，算出来的力矩由两个轮子分担
robot.K_balance = K_lqr / 2; 

%% 4. 支撑控制器参数 (VMC Parameters)
robot.kp_leg = 3000;  % 虚拟弹簧刚度 (N/m) - 撑起机身的关键
robot.kd_leg = 50;    % 虚拟阻尼 (N*s/m) - 防止震荡

disp('========================================');
disp('Robot Parameters Initialized Successfully');
disp('Initial Height (m):'); disp(robot.H0);
disp('LQR Gain (Half for each wheel):'); disp(robot.K_balance);
disp('========================================');