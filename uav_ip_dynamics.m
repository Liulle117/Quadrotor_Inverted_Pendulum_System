function dx = uav_ip_dynamics(t, x, u, params)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：3D 水平 UAV + 球形倒立摆的动力学方程
% 状态：x = [px; vx; y; vy; z; vz; pitch; pitch_rate; roll; roll_rate; theta_x; qx; theta_y; qy]
% 输入：u = [T; tau_pitch; tau_roll]
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

px_dot = x(2); %#ok<NASGU>
y_dot = x(4); %#ok<NASGU>
pitch = x(7);
pitch_rate = x(8);
roll = x(9);
roll_rate = x(10);
theta_x = x(11);
qx = x(12);
theta_y = x(13);
qy = x(14);

T = u(1);
tau_pitch = u(2);
tau_roll = u(3);

M = params.M;
m = params.m;
L = params.L;
g = params.g;
J_pitch = params.J_pitch;
J_roll = params.J_roll;

% 有界的风扰动/力矩扰动，保持轨迹更真实但稳定
dFx = 0.08 * sin(2*pi*0.7*t) + 0.025 * sin(2*pi*2.3*t + 0.4);
dFy = 0.06 * sin(2*pi*0.9*t + 1.1) + 0.020 * sin(2*pi*1.8*t + 0.2);
dFz = 0.05 * sin(2*pi*0.6*t + 0.5);
dTauPitch = 0.006 * sin(2*pi*1.1*t + 0.7);
dTauRoll = 0.006 * sin(2*pi*1.3*t + 0.2);

% 小角近似下的水平推力分量：俯仰推动 X 轴，横滚推动 Y 轴
Fx = T * sin(pitch) + dFx;
Fy = T * sin(roll) + dFy;
Fz = T * cos(pitch) * cos(roll) + dFz;
zdd = Fz / (M + m) - g;

% 球形倒立摆在 X/Y 平面上的投影。每个平面具有相同的小车-摆耦合，共享 UAV 质量和摆长。
den_x = M + m * sin(theta_x)^2;
xdd_num = Fx - m * g * sin(theta_x) * cos(theta_x) + m * L * qx^2 * sin(theta_x);
xdd = xdd_num / den_x;

den_y = M + m * sin(theta_y)^2;
ydd_num = Fy - m * g * sin(theta_y) * cos(theta_y) + m * L * qy^2 * sin(theta_y);
ydd = ydd_num / den_y;

theta_x_dd = (g * sin(theta_x) - xdd * cos(theta_x)) / L;
theta_y_dd = (g * sin(theta_y) - ydd * cos(theta_y)) / L;

roll_dd = (tau_roll + dTauRoll) / J_roll;

dx = zeros(12, 1);
dx = zeros(14, 1);
dx(1) = x(2);
dx(2) = xdd;
dx(3) = x(4);
dx(4) = ydd;
dx(5) = x(6);
dx(6) = zdd;
dx(7) = pitch_rate;
dx(8) = pitch_dd;
dx(9) = roll_rate;
dx(10) = roll_dd;
dx(11) = qx;
dx(12) = theta_x_dd;
dx(13) = qy;
dx(14) = theta_y_dd;
end
