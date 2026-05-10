function run_uav_main()
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：运行 Simulink UAV-IP 模型并复用主可视化程序
% 说明：本入口运行 simulink/uav_ip_pid_lqr_closed_loop.slx。旧的
% main.m 执行手写的 MATLAB RK4 仿真；本文件为基于 Simulink 的运行路径。
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clc;
close all;

project_dir = fileparts(mfilename('fullpath'));
simulink_dir = fullfile(project_dir, 'simulink');
addpath(project_dir);
addpath(simulink_dir);

[params, ~, x_desired] = uav_ip_default_params();

model = 'uav_ip_pid_lqr_closed_loop';
model_file = fullfile(simulink_dir, [model '.slx']);

fprintf('Regenerating Simulink model from create_uav_ip_pid_lqr_simulink_model.m...\n');
create_uav_ip_pid_lqr_simulink_model();

load_system(model_file);
open_system(model);

fprintf('Running Simulink model: %s\n', model_file);
sim_out = sim(model, ...
    'StopTime', num2str(params.sim.T_end), ...
    'ReturnWorkspaceOutputs', 'on');

[t_vec, x_hist] = read_workspace_signal(sim_out, 'x_sim');
[u_t, u_hist] = read_workspace_signal(sim_out, 'u_sim');

if numel(u_t) ~= numel(t_vec) || max(abs(u_t(:) - t_vec(:))) > 1e-9
    u_hist = interp1(u_t(:), u_hist, t_vec(:), 'previous', 'extrap');
end

[pid_hist, y_pid_hist, z_pid_hist] = replay_pid_history(t_vec, x_hist, params, x_desired);

assignin('base', 'uav_slx_t', t_vec);
assignin('base', 'uav_slx_x_hist', x_hist);
assignin('base', 'uav_slx_u_hist', u_hist);
assignin('base', 'uav_slx_pid_hist', pid_hist);
assignin('base', 'uav_slx_y_pid_hist', y_pid_hist);
assignin('base', 'uav_slx_z_pid_hist', z_pid_hist);

visualize_uav_results(t_vec, x_hist, u_hist, params, x_desired, ...
    'pid_hist', pid_hist, ...
    'y_pid_hist', y_pid_hist, ...
    'z_pid_hist', z_pid_hist, ...
    'title_prefix', 'Simulink SLX');

fprintf('Simulink run data exported to uav_slx_t, uav_slx_x_hist, uav_slx_u_hist, uav_slx_pid_hist, uav_slx_y_pid_hist, uav_slx_z_pid_hist.\n');
end

function [t, values] = read_workspace_signal(sim_out, signal_name)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：从 Simulink 输出对象中读取指定信号，兼容 timeseries 和结构体格式
% 输入：
%   sim_out     - Simulink 输出对象（sim 返回值）
%   signal_name - 信号名（字符串），如 'x_sim' 或 'u_sim'
% 输出：
%   t      - 时间向量
%   values - 信号值矩阵（样本 x 维度）
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
signal = sim_out.get(signal_name);

if isa(signal, 'timeseries')
    t = signal.Time(:);
    values = signal.Data;
elseif isstruct(signal) && isfield(signal, 'time') && isfield(signal, 'signals')
    t = signal.time(:);
    values = signal.signals.values;
else
    error('run_uav_main:UnsupportedSignal', ...
        'Unsupported format for signal "%s".', signal_name);
end

values = squeeze(values);
if size(values, 1) ~= numel(t) && size(values, 2) == numel(t)
    values = values.';
end

if size(values, 1) ~= numel(t)
    error('run_uav_main:SignalShapeMismatch', ...
        'Signal "%s" has %d time samples but value size is [%s].', ...
        signal_name, numel(t), num2str(size(values)));
end
end

function [pid_hist, y_pid_hist, z_pid_hist] = replay_pid_history(t_vec, x_hist, params, x_desired)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：重放 PID 历史以便可视化（从状态轨迹重新计算每时刻的 PID 输出与中间量）
% 输入：
%   t_vec    - 时间向量
%   x_hist   - 状态历史（样本 x 状态维）
%   params   - 参数结构体
%   x_desired- 期望参考
% 输出：
%   pid_hist   - x 轴 PID 历史，每行 [err, P, I, D, v_ref_raw, v_ref]
%   y_pid_hist - y 轴 PID 历史，每行 [y_err, P, I, D, Fy]
%   z_pid_hist - z 轴 PID 历史，每行 [z_err, P, I, D, z_acc_cmd]
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
pid_hist = zeros(numel(t_vec), 6);   % [err, P, I, D, v_ref_raw, v_ref]
y_pid_hist = zeros(numel(t_vec), 5); % [y_err, P, I, D, Fy]
z_pid_hist = zeros(numel(t_vec), 5); % [z_err, P, I, D, z_acc_cmd]

params.controller.reset = true;
[~, ~] = uav_ip_controller(x_desired, x_hist(1, :).', params);
params.controller.reset = false;

for k = 1:numel(t_vec)
    x_now = x_hist(k, :).';
    [~, debug_info] = uav_ip_controller(x_desired, x_now, params);
    pid_hist(k, :) = [ ...
        debug_info.pos_err, ...
        params.pid.Kp * debug_info.pos_err, ...
        params.pid.Ki * debug_info.pid_integral, ...
        params.pid.Kd * (-x_now(2)), ...
        debug_info.v_ref_raw, ...
        debug_info.v_ref];
    y_pid_hist(k, :) = [ ...
        debug_info.y_err, ...
        params.pid_y.Kp * debug_info.y_err, ...
        params.pid_y.Ki * debug_info.y_pid_integral, ...
        params.pid_y.Kd * (-x_now(4)), ...
        debug_info.tau_roll];
    z_pid_hist(k, :) = [ ...
        debug_info.z_err, ...
        params.pid_z.Kp * debug_info.z_err, ...
        params.pid_z.Ki * debug_info.z_pid_integral, ...
        params.pid_z.Kd * (-x_now(6)), ...
        debug_info.z_acc_cmd];
end
end
