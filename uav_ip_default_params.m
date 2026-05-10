function [params, x0, x_desired] = uav_ip_default_params()
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：为 MATLAB 脚本与 Simulink 运行提供共享参数
% 输出：
%   params    - 参数结构体，包含物理量、PID/LQR 增益、饱和和噪声设置
%   x0        - 初始状态向量
%   x_desired - 默认期望参考结构体
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

params = struct();

% 物理参数
params.M = 1.2;         % UAV 质量 [kg]
params.m = 0.2;         % 摆杆质量 [kg]
params.L = 0.35;        % 摆杆长度 [m]
params.g = 9.81;        % 重力加速度 [m/s^2]
params.J_pitch = 0.03;  % UAV 绕俯仰轴的转动惯量 [kg*m^2]
params.J_roll = 0.03;   % UAV 绕横滚轴的转动惯量 [kg*m^2]
params.J = params.J_pitch;

% 仿真设置
params.sim.dt = 0.002;
params.sim.T_end = 50.0;

% 外环 PID：位置误差 -> 生成慢变化的速度参考
params.pid_x.Kp = 0.35;
params.pid_x.Ki = 0.04;
params.pid_x.Kd = 0.08;
params.pid_x.Kaw = 0.8;
params.pid_y.Kp = 0.35;
params.pid_y.Ki = 0.04;
params.pid_y.Kd = 0.08;
params.pid_y.Kaw = 0.8;
params.pid_z.Kp = 2.20;
params.pid_z.Ki = 0.18;
params.pid_z.Kd = 1.80;
params.pid_z.Kaw = 0.6;
params.pid = params.pid_x;

% 单个横向轴的内环 LQR 权重：
% xi = [位置误差, 速度误差, 姿态, 姿态角速度, 摆杆角度, 摆杆角速度]
params.lqr.Q = diag([18, 10, 80, 4, 650, 45]);
params.lqr.R = 1.8;

% 执行器/参考的饱和限制
params.sat.v_ref_max = 0.45;
params.sat.v_ref_rate = 0.8;
params.sat.tau_max = 3.0;
params.sat.T_min = 2.0;
params.sat.T_max = 30.0;
params.sat.z_acc_max = 2.5;

% MATLAB 脚本仿真中使用的有界测量/执行器噪声设置
params.noise.enable = true;
params.noise.seed = 7;
params.noise.meas_std = [ ...
    0.008; 0.025; ...
    0.008; 0.025; ...
    0.006; 0.020; ...
    deg2rad(0.25); 0.025; ...
    deg2rad(0.25); 0.025; ...
    deg2rad(0.18); 0.025; ...
    deg2rad(0.18); 0.025];
params.noise.actuator_std = [0.045; 0.010; 0.010];
params.noise.thrust_std = params.noise.actuator_std(1);
params.noise.torque_std = params.noise.actuator_std(2);

x0 = [ ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    deg2rad(0.5); 0.0; ...
    deg2rad(-0.4); 0.0];
% 状态向量含义：
% x = [px; vx; y; vy; z; vz; pitch; pitch_rate; roll; roll_rate; theta_x; qx; theta_y; qy]
x0 = [ ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    0.0; 0.0; ...
    deg2rad(0.5); 0.0; ...
    deg2rad(-0.4); 0.0];

% 期望参考命令（默认值）
x_desired = struct();
x_desired.x = 1.0;
x_desired.p = x_desired.x;
x_desired.y = 0.4;
x_desired.z = 0.25;
end
