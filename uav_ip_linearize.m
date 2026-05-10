function [A, B] = uav_ip_linearize(params)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：在直立悬停平衡点对全状态模型线性化，返回 A, B 矩阵
% 状态：xi = [位置误差 p_err; 速度误差 v_err; 航向角 phi; 角速度 omega; 摆角 theta; 摆角速度 q]
% 输入：ui = tau（控制力矩）
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

M = params.M;
m = params.m;
L = params.L;
g = params.g;
J = params.J;

phi_to_xdd = (M + m) * g / M;
theta_to_xdd = -m * g / M;

A = zeros(6, 6);
A(1, 2) = 1;
A(2, 3) = phi_to_xdd;
A(2, 5) = theta_to_xdd;
A(3, 4) = 1;
A(5, 6) = 1;
A(6, 3) = -phi_to_xdd / L;
A(6, 5) = (g - theta_to_xdd) / L;

B = zeros(6, 1);
B(4) = 1 / J;
end
