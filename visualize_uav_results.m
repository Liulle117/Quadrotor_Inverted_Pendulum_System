function visualize_uav_results(t_vec, x_hist, u_hist, params, x_desired, varargin)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：绘制常见的 UAV 倒立摆仿真结果（位置、摆角、控制输入及 PID 历史）
% 输入：
%   t_vec    - 时间向量
%   x_hist   - 状态历史矩阵（样本 x 状态维）
%   u_hist   - 控制输入历史矩阵
%   params   - 参数结构体
%   x_desired- 期望参考结构体
% 可选 Name-Value:
%   'pid_hist', 'y_pid_hist', 'z_pid_hist', 'x_meas_hist', 'title_prefix', 'animate_3d'
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

opts = struct();
opts.pid_hist = [];
opts.y_pid_hist = [];
opts.z_pid_hist = [];
opts.x_meas_hist = [];
opts.title_prefix = '';
opts.animate_3d = true;

if mod(numel(varargin), 2) ~= 0
    error('visualize_uav_results:InvalidOptions', 'Options must be name-value pairs.');
end

for idx = 1:2:numel(varargin)
    name = varargin{idx};
    value = varargin{idx + 1};
    if ~isfield(opts, name)
        error('visualize_uav_results:UnknownOption', 'Unknown option: %s', name);
    end
    opts.(name) = value;
end

prefix = opts.title_prefix;
if ~isempty(prefix)
    prefix = [prefix ' - '];
end

try
    figure('Name', [prefix 'UAV Position']);
    plot(t_vec, x_hist(:, 1), 'LineWidth', 1.5);
    hold on;
    if size(x_hist, 2) >= 12
        plot(t_vec, x_hist(:, 3), 'LineWidth', 1.5);
        if size(x_hist, 2) >= 14
            plot(t_vec, x_hist(:, 5), 'LineWidth', 1.5);
            legend('x position', 'y position', 'z position', 'Location', 'best');
        else
            legend('x position', 'y position', 'Location', 'best');
        end
    end
    grid on;
    xlabel('Time [s]');
    ylabel('Position [m]');
    title([prefix 'UAV X-Y Position Trajectory']);

    figure('Name', [prefix 'Pendulum Angle']);
    plot(t_vec, rad2deg(x_hist(:, 9)), 'LineWidth', 1.5);
    hold on;
    if size(x_hist, 2) >= 12
        plot(t_vec, rad2deg(x_hist(:, 11)), 'LineWidth', 1.5);
        legend('\theta_x', '\theta_y', 'Location', 'best');
    end
    grid on;
    xlabel('Time [s]');
    ylabel('Pendulum Angle [deg]');
    title([prefix 'Pendulum Angle Convergence']);

    figure('Name', [prefix 'Control Inputs']);
    subplot(3, 1, 1);
    plot(t_vec, u_hist(:, 1), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Thrust T [N]');
    title('Total Thrust');

    subplot(3, 1, 2);
    plot(t_vec, u_hist(:, 2), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('\tau_{pitch} [N*m]');
    title('Pitch Torque');

    subplot(3, 1, 3);
    if size(u_hist, 2) >= 3
        plot(t_vec, u_hist(:, 3), 'LineWidth', 1.5);
    else
        plot(t_vec, zeros(size(t_vec)), 'LineWidth', 1.5);
    end
    grid on;
    xlabel('Time [s]');
    ylabel('\tau_{roll} [N*m]');
    title('Roll Torque');

    if ~isempty(opts.pid_hist)
        pid_hist = opts.pid_hist;

        figure('Name', [prefix 'PID Outer Loop Visualization'], 'Color', 'w');
        subplot(3, 1, 1);
        plot(t_vec, pid_hist(:, 1), 'LineWidth', 1.3);
        grid on;
        xlabel('Time [s]');
        ylabel('Position error [m]');
        title('PID Position Error');

        subplot(3, 1, 2);
        plot(t_vec, pid_hist(:, 2), 'LineWidth', 1.2);
        hold on;
        plot(t_vec, pid_hist(:, 3), 'LineWidth', 1.2);
        plot(t_vec, pid_hist(:, 4), 'LineWidth', 1.2);
        grid on;
        xlabel('Time [s]');
        ylabel('PID terms [m/s]');
        title('PID Contributions to Velocity Reference');
        legend('Kp e', 'Ki \int e dt', 'Kd de/dt', 'Location', 'best');

        subplot(3, 1, 3);
        plot(t_vec, pid_hist(:, 5), '--', 'LineWidth', 1.1);
        hold on;
        plot(t_vec, pid_hist(:, 6), 'LineWidth', 1.4);
        grid on;
        xlabel('Time [s]');
        ylabel('Velocity reference [m/s]');
        title('Raw vs Saturated/Rate-Limited Velocity Reference');
        legend('v ref raw', 'v ref limited', 'Location', 'best');
    end

    if ~isempty(opts.y_pid_hist)
        y_pid_hist = opts.y_pid_hist;

        figure('Name', [prefix 'Y PID Visualization'], 'Color', 'w');
        subplot(3, 1, 1);
        plot(t_vec, y_pid_hist(:, 1), 'LineWidth', 1.3);
        grid on;
        xlabel('Time [s]');
        ylabel('Y error [m]');
        title('Y PID Position Error');

        subplot(3, 1, 2);
        plot(t_vec, y_pid_hist(:, 2), 'LineWidth', 1.2);
        hold on;
        plot(t_vec, y_pid_hist(:, 3), 'LineWidth', 1.2);
        plot(t_vec, y_pid_hist(:, 4), 'LineWidth', 1.2);
        grid on;
        xlabel('Time [s]');
        ylabel('PID terms [m/s^2]');
        title('Y PID Contributions');
        legend('Kp e_y', 'Ki \int e_y dt', 'Kd de_y/dt', 'Location', 'best');

        subplot(3, 1, 3);
        plot(t_vec, y_pid_hist(:, 5), 'LineWidth', 1.4);
        grid on;
        xlabel('Time [s]');
        ylabel('\tau_{roll} [N*m]');
        title('Y Axis LQR Roll Torque');
    end

    if ~isempty(opts.z_pid_hist)
        z_pid_hist = opts.z_pid_hist;

        figure('Name', [prefix 'Z PID Visualization'], 'Color', 'w');
        subplot(3, 1, 1);
        plot(t_vec, z_pid_hist(:, 1), 'LineWidth', 1.3);
        grid on;
        xlabel('Time [s]');
        ylabel('Z error [m]');
        title('Z PID Height Error');

        subplot(3, 1, 2);
        plot(t_vec, z_pid_hist(:, 2), 'LineWidth', 1.2);
        hold on;
        plot(t_vec, z_pid_hist(:, 3), 'LineWidth', 1.2);
        plot(t_vec, z_pid_hist(:, 4), 'LineWidth', 1.2);
        grid on;
        xlabel('Time [s]');
        ylabel('PID terms [m/s^2]');
        title('Z PID Contributions');
        legend('Kp e_z', 'Ki \int e_z dt', 'Kd de_z/dt', 'Location', 'best');

        subplot(3, 1, 3);
        plot(t_vec, z_pid_hist(:, 5), 'LineWidth', 1.4);
        grid on;
        xlabel('Time [s]');
        ylabel('z acc cmd [m/s^2]');
        title('Z PID Acceleration Command');
    end

    if ~isempty(opts.x_meas_hist)
        x_meas_hist = opts.x_meas_hist;

        figure('Name', [prefix 'Noise Effect on Measurements'], 'Color', 'w');
        subplot(2, 1, 1);
        plot(t_vec, x_hist(:, 1), 'LineWidth', 1.4);
        hold on;
        plot(t_vec, x_meas_hist(:, 1), '.', 'MarkerSize', 4);
        grid on;
        xlabel('Time [s]');
        ylabel('Position p [m]');
        title('True vs Noisy Measured Position');
        legend('true p', 'measured p', 'Location', 'best');

        subplot(2, 1, 2);
        plot(t_vec, rad2deg(x_hist(:, 9)), 'LineWidth', 1.4);
        hold on;
        plot(t_vec, rad2deg(x_meas_hist(:, 9)), '.', 'MarkerSize', 4);
        grid on;
        xlabel('Time [s]');
        ylabel('Pendulum angle \theta [deg]');
        title('True vs Noisy Measured Pendulum Angle');
        legend('true \theta', 'measured \theta', 'Location', 'best');
    end

    if opts.animate_3d
        plot_3d_animation(t_vec, x_hist, params, x_desired, prefix);
    end

    fprintf('Simulation complete. Figures displayed.\n');
catch ME
    fprintf('Could not display figures (GUI mode): %s\n', ME.message);
end
end

function plot_3d_animation(t_vec, x_hist, params, x_desired, prefix)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：在 3D 视图中以动画形式展示 UAV 与倒立摆的运动轨迹
% 输入：
%   t_vec    - 时间向量
%   x_hist   - 状态历史矩阵
%   params   - 参数结构体（包含摆长等信息）
%   x_desired- 期望参考结构体（用于绘制目标点）
%   prefix   - 标题前缀字符串
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
figure('Name', [prefix '3D UAV Inverted Pendulum Animation'], 'Color', 'w');
ax = axes();
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
view(ax, 42, 24);
xlabel(ax, 'X Position [m]');
ylabel(ax, 'Y Position [m]');
zlabel(ax, 'Z Position [m]');
title(ax, [prefix '3D UAV-Inverted Pendulum Animation']);

p_traj = x_hist(:, 1);
if size(x_hist, 2) >= 12
    y_traj = x_hist(:, 3);
else
    y_traj = zeros(size(p_traj));
end
if size(x_hist, 2) >= 14
    z_pivot = x_hist(:, 5);
    pitch_traj = x_hist(:, 7);
    roll_traj = x_hist(:, 9);
    theta_x_traj = x_hist(:, 11);
    theta_y_traj = x_hist(:, 13);
else
    z_pivot = zeros(size(p_traj));
    pitch_traj = x_hist(:, 5);
    roll_traj = x_hist(:, 7);
    theta_x_traj = x_hist(:, 9);
    theta_y_traj = x_hist(:, 11);
end
y_pivot = y_traj;

body_half_span = 0.22;
body_half_width = 0.10;
rotor_height = 0.015;
axis_padding = 0.45;
xlim(ax, [min(p_traj) - axis_padding, max(p_traj) + axis_padding]);
ylim(ax, [min(y_traj) - axis_padding, max(y_traj) + axis_padding]);
zlim(ax, [min(z_pivot) - 0.45, max(z_pivot) + params.L + 0.25]);

path_handle = plot3(ax, p_traj(1), y_pivot(1), z_pivot(1), ...
    'Color', [0.15, 0.35, 0.85], 'LineWidth', 1.6);
body_x_handle = plot3(ax, nan, nan, nan, 'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
body_y_handle = plot3(ax, nan, nan, nan, 'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
rotor_handle = scatter3(ax, nan(4, 1), nan(4, 1), nan(4, 1), ...
    42, [0.10, 0.55, 0.70], 'filled');
rod_handle = plot3(ax, nan, nan, nan, 'Color', [0.85, 0.20, 0.10], 'LineWidth', 2.0);
bob_handle = scatter3(ax, nan, nan, nan, 70, [0.95, 0.10, 0.05], 'filled');
pivot_handle = scatter3(ax, nan, nan, nan, 45, [0.05, 0.05, 0.05], 'filled');
if isfield(x_desired, 'y')
    y_ref = x_desired.y;
else
    y_ref = 0;
end
if isfield(x_desired, 'z')
    z_ref = x_desired.z;
else
    z_ref = 0;
end
target_handle = scatter3(ax, x_desired.p, y_ref, z_ref, 55, [0.15, 0.65, 0.25], 'p', 'filled');
x_limits = xlim(ax);
z_limits = zlim(ax);
info_handle = text(ax, x_limits(1) + 0.05, 0.24, z_limits(2) - 0.08, '', ...
    'FontSize', 10, 'BackgroundColor', 'w', 'Margin', 6, 'EdgeColor', [0.8, 0.8, 0.8]);

legend(ax, [path_handle, body_x_handle, rod_handle, target_handle], ...
    {'UAV path', 'UAV body', 'Pendulum', 'Target'}, 'Location', 'best');

dt = mean(diff(t_vec));
playback_stride = max(1, round(0.01 / dt));
frame_idx = unique([1:playback_stride:numel(t_vec), numel(t_vec)]);

for kk = frame_idx
    pivot = [p_traj(kk), y_traj(kk), z_pivot(kk)];
    pitch_now = pitch_traj(kk);
    roll_now = roll_traj(kk);
    theta_x_now = theta_x_traj(kk);
    theta_y_now = theta_y_traj(kk);

    body_x = [cos(pitch_now), 0, sin(pitch_now)];
    body_y = [0, cos(roll_now), sin(roll_now)];
    arm_x = body_half_span * body_x;
    arm_y = body_half_width * body_y;
    rotor_centers = [pivot + arm_x;
                     pivot - arm_x;
                     pivot + arm_y;
                     pivot - arm_y];
    bob = pivot + params.L * [sin(theta_x_now), sin(theta_y_now), cos(theta_x_now) * cos(theta_y_now)];

    set(path_handle, 'XData', p_traj(1:kk), 'YData', y_pivot(1:kk), 'ZData', z_pivot(1:kk));
    set(body_x_handle, ...
        'XData', [pivot(1) - arm_x(1), pivot(1) + arm_x(1)], ...
        'YData', [pivot(2) - arm_x(2), pivot(2) + arm_x(2)], ...
        'ZData', [pivot(3) - arm_x(3), pivot(3) + arm_x(3)]);
    set(body_y_handle, ...
        'XData', [pivot(1) - arm_y(1), pivot(1) + arm_y(1)], ...
        'YData', [pivot(2) - arm_y(2), pivot(2) + arm_y(2)], ...
        'ZData', [pivot(3) - arm_y(3), pivot(3) + arm_y(3)]);
    set(rotor_handle, ...
        'XData', rotor_centers(:, 1), ...
        'YData', rotor_centers(:, 2), ...
        'ZData', rotor_centers(:, 3) + rotor_height);
    set(rod_handle, ...
        'XData', [pivot(1), bob(1)], ...
        'YData', [pivot(2), bob(2)], ...
        'ZData', [pivot(3), bob(3)]);
    set(bob_handle, 'XData', bob(1), 'YData', bob(2), 'ZData', bob(3));
    set(pivot_handle, 'XData', pivot(1), 'YData', pivot(2), 'ZData', pivot(3));

    status_text = sprintf('t = %.2f s\nx = %.3f m\ny = %.3f m\nz = %.3f m\npitch = %.2f deg\nroll = %.2f deg\ntheta_x = %.2f deg\ntheta_y = %.2f deg', ...
        t_vec(kk), p_traj(kk), y_traj(kk), z_pivot(kk), rad2deg(pitch_now), rad2deg(roll_now), ...
        rad2deg(theta_x_now), rad2deg(theta_y_now));
    set(info_handle, ...
        'String', status_text, ...
        'Position', [x_limits(1) + 0.05, 0.24, z_limits(2) - 0.08]);

    drawnow;
end
end
