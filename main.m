clc;
clear;
close all;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：主脚本，使用 RK4 或 Simulink 路径运行 UAV 倒立摆仿真并保存/可视化结果
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% =========================
% 参数（可调）
% =========================
[params, x0, x_desired] = uav_ip_default_params();

% =========================
% 预分配
% =========================
n_x = numel(x0);
n_u = 3;
N = floor(params.sim.T_end / params.sim.dt) + 1;
t_vec = (0:N-1)' * params.sim.dt;

x_hist = zeros(N, n_x);
u_hist = zeros(N, n_u);
x_meas_hist = zeros(N, n_x);
pid_hist = zeros(N, 6);   % [err, P, I, D, v_ref_raw, v_ref]
y_pid_hist = zeros(N, 5); % [y_err, P, I, D, Fy]
z_pid_hist = zeros(N, 5); % [z_err, P, I, D, z_acc_cmd]

x = x0;
x_hist(1, :) = x.';
x_meas_hist(1, :) = x.';

if params.noise.enable
    rng(params.noise.seed, 'twister');
end

% 在仿真前重置控制器内部记忆
params.controller.reset = true;
[~, ~] = uav_ip_controller(x_desired, x, params);
params.controller.reset = false;

% =========================
% 日志文件设置
% =========================
% 使用时间戳确保每次运行的文件名唯一
timestamp = datestr(now, 'yyyymmdd_HHMMSS');
log_file = sprintf('simulation_log_%s.txt', timestamp);

% Try opening the file
fid = fopen(log_file, 'w');
if fid < 0
    warning('Failed to open log file: %s. Logging disabled.', log_file);
    fid = [];
else
    cleanup_obj = onCleanup(@() fclose(fid)); %#ok<NASGU>
    fprintf(fid, 'Simulation start wall-time: %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
    fprintf(fid, 'Format: Time | XErr | YErr | ZErr | ThetaX | ThetaY | XRefVel | T | TauPitch | TauRoll | Saturation\n');
    fprintf('Logging to: %s\n', log_file);
end

% =========================
% 闭环仿真主循环
% =========================
for k = 1:N-1
    t = t_vec(k);

    if params.noise.enable
        meas_noise = params.noise.meas_std(:) .* randn(n_x, 1);
    else
        meas_noise = zeros(n_x, 1);
    end
    x_meas = x + meas_noise;
    x_meas_hist(k, :) = x_meas.';

    [u_cmd, debug_info] = uav_ip_controller(x_desired, x_meas, params);

    if params.noise.enable
        if isfield(params.noise, 'actuator_std')
            u_noise = params.noise.actuator_std(:) .* randn(n_u, 1);
        else
            u_noise = [params.noise.thrust_std; params.noise.torque_std; 0] .* randn(n_u, 1);
        end
    else
        u_noise = zeros(n_u, 1);
    end
    u = [ ...
        min(max(u_cmd(1) + u_noise(1), params.sat.T_min), params.sat.T_max); ...
        min(max(u_cmd(2) + u_noise(2), -params.sat.tau_max), params.sat.tau_max); ...
        min(max(u_cmd(3) + u_noise(3), -params.sat.tau_max), params.sat.tau_max)];
    u_hist(k, :) = u.';

    pid_hist(k, :) = [ ...
        debug_info.pos_err, ...
        params.pid_x.Kp * debug_info.pos_err, ...
        params.pid_x.Ki * debug_info.pid_integral, ...
        params.pid_x.Kd * (-x_meas(2)), ...
        debug_info.v_ref_raw, ...
        debug_info.v_ref];
    y_pid_hist(k, :) = [ ...
        debug_info.y_err, ...
        params.pid_y.Kp * debug_info.y_err, ...
        params.pid_y.Ki * debug_info.y_pid_integral, ...
        params.pid_y.Kd * (-x_meas(4)), ...
        debug_info.tau_roll];
    z_pid_hist(k, :) = [ ...
        debug_info.z_err, ...
        params.pid_z.Kp * debug_info.z_err, ...
        params.pid_z.Ki * debug_info.z_pid_integral, ...
        params.pid_z.Kd * (-x_meas(6)), ...
        debug_info.z_acc_cmd];

    % 四阶 Runge-Kutta 积分
    k1 = uav_ip_dynamics(t, x, u, params);
    k2 = uav_ip_dynamics(t + 0.5 * params.sim.dt, x + 0.5 * params.sim.dt * k1, u, params);
    k3 = uav_ip_dynamics(t + 0.5 * params.sim.dt, x + 0.5 * params.sim.dt * k2, u, params);
    k4 = uav_ip_dynamics(t + params.sim.dt, x + params.sim.dt * k3, u, params);
    x = x + (params.sim.dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);

    x_hist(k+1, :) = x.';

    if ~isempty(fid)
        fprintf(fid, ['Time: %.2fs | XErr: %.4f | YErr: %.4f | ZErr: %.4f | ThetaX: %.2fdeg | ThetaY: %.2fdeg | XRefVel: %.4f | ' ...
                      'T: %.4f | TauPitch: %.4f | TauRoll: %.4f | Saturation: %s\n'], ...
                      t, ...
                      debug_info.pos_err, ...
                      debug_info.y_err, ...
                      debug_info.z_err, ...
                      debug_info.pend_angle_deg, ...
                      debug_info.pend_y_angle_deg, ...
                      debug_info.v_ref, ...
                      u(1), ...
                      debug_info.tau_pitch, ...
                      debug_info.tau_roll, ...
                      char(debug_info.saturation));
    end
end

u_hist(end, :) = u_hist(end-1, :);
x_meas_hist(end, :) = x_meas_hist(end-1, :);
pid_hist(end, :) = pid_hist(end-1, :);
y_pid_hist(end, :) = y_pid_hist(end-1, :);
z_pid_hist(end, :) = z_pid_hist(end-1, :);

% =========================
% Visualization
% =========================
visualize_uav_results(t_vec, x_hist, u_hist, params, x_desired, ...
    'pid_hist', pid_hist, ...
    'y_pid_hist', y_pid_hist, ...
    'z_pid_hist', z_pid_hist, ...
    'x_meas_hist', x_meas_hist, ...
    'title_prefix', 'MATLAB RK4');
return;

try
    figure('Name', 'UAV Position');
    plot(t_vec, x_hist(:, 1), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Position p [m]');
    title('UAV Position Trajectory');

    figure('Name', 'Pendulum Angle');
    plot(t_vec, rad2deg(x_hist(:, 5)), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Pendulum Angle \theta [deg]');
    title('Pendulum Angle Convergence');

    figure('Name', 'Control Inputs');
    subplot(2, 1, 1);
    plot(t_vec, u_hist(:, 1), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Thrust T [N]');
    title('Total Thrust');

    subplot(2, 1, 2);
    plot(t_vec, u_hist(:, 2), 'LineWidth', 1.5);
    grid on;
    xlabel('Time [s]');
    ylabel('Torque \tau [N*m]');
    title('Attitude Torque');

    figure('Name', 'PID Outer Loop Visualization', 'Color', 'w');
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

    figure('Name', 'Noise Effect on Measurements', 'Color', 'w');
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
    plot(t_vec, rad2deg(x_hist(:, 5)), 'LineWidth', 1.4);
    hold on;
    plot(t_vec, rad2deg(x_meas_hist(:, 5)), '.', 'MarkerSize', 4);
    grid on;
    xlabel('Time [s]');
    ylabel('Pendulum angle \theta [deg]');
    title('True vs Noisy Measured Pendulum Angle');
    legend('true \theta', 'measured \theta', 'Location', 'best');

    figure('Name', '3D UAV Inverted Pendulum Animation', 'Color', 'w');
    ax = axes();
    hold(ax, 'on');
    grid(ax, 'on');
    axis(ax, 'equal');
    view(ax, 42, 24);
    xlabel(ax, 'X Position [m]');
    ylabel(ax, 'Y Position [m]');
    zlabel(ax, 'Z Position [m]');
    title(ax, '3D UAV-Inverted Pendulum Animation');

    p_traj = x_hist(:, 1);
    phi_traj = x_hist(:, 3);
    theta_traj = x_hist(:, 5);
    z_pivot = zeros(size(p_traj));
    y_pivot = zeros(size(p_traj));

    body_half_span = 0.22;
    body_half_width = 0.10;
    rotor_height = 0.015;
    axis_padding = 0.45;
    xlim(ax, [min(p_traj) - axis_padding, max(p_traj) + axis_padding]);
    ylim(ax, [-0.35, 0.35]);
    zlim(ax, [-0.45, params.L + 0.25]);

    path_handle = plot3(ax, p_traj(1), y_pivot(1), z_pivot(1), ...
        'Color', [0.15, 0.35, 0.85], 'LineWidth', 1.6);
    body_x_handle = plot3(ax, nan, nan, nan, 'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
    body_y_handle = plot3(ax, nan, nan, nan, 'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
    rotor_handle = scatter3(ax, nan(4, 1), nan(4, 1), nan(4, 1), ...
        42, [0.10, 0.55, 0.70], 'filled');
    rod_handle = plot3(ax, nan, nan, nan, 'Color', [0.85, 0.20, 0.10], 'LineWidth', 2.0);
    bob_handle = scatter3(ax, nan, nan, nan, 70, [0.95, 0.10, 0.05], 'filled');
    pivot_handle = scatter3(ax, nan, nan, nan, 45, [0.05, 0.05, 0.05], 'filled');
    target_handle = scatter3(ax, x_desired.p, 0, 0, 55, [0.15, 0.65, 0.25], 'p', 'filled');
    x_limits = xlim(ax);
    z_limits = zlim(ax);
    info_handle = text(ax, x_limits(1) + 0.05, 0.24, z_limits(2) - 0.08, '', ...
        'FontSize', 10, 'BackgroundColor', 'w', 'Margin', 6, 'EdgeColor', [0.8, 0.8, 0.8]);

    legend(ax, [path_handle, body_x_handle, rod_handle, target_handle], ...
        {'UAV path', 'UAV body', 'Pendulum', 'Target'}, 'Location', 'best');

    playback_stride = max(1, round(0.01 / params.sim.dt));
    frame_idx = unique([1:playback_stride:N, N]);

    for kk = frame_idx
        pivot = [p_traj(kk), 0, z_pivot(kk)];
        phi_now = phi_traj(kk);
        theta_now = theta_traj(kk);

        body_x = [cos(phi_now), 0, sin(phi_now)];
        body_y = [0, 1, 0];
        arm_x = body_half_span * body_x;
        arm_y = body_half_width * body_y;
        rotor_centers = [pivot + arm_x;
                         pivot - arm_x;
                         pivot + arm_y;
                         pivot - arm_y];
        bob = pivot + params.L * [sin(theta_now), 0, cos(theta_now)];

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

        status_text = sprintf('t = %.2f s\np = %.3f m\nphi = %.2f deg\ntheta = %.2f deg', ...
            t_vec(kk), p_traj(kk), rad2deg(phi_now), rad2deg(theta_now));
        set(info_handle, ...
            'String', status_text, ...
            'Position', [x_limits(1) + 0.05, 0.24, z_limits(2) - 0.08]);

        drawnow;
    end
    
    fprintf('Simulation complete. Figures displayed.\n');
catch ME
    fprintf('Could not display figures (GUI mode): %s\n', ME.message);
end
