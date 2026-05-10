clc;
clear;
close all;

% Run the PID+LQR Simulink model and visualize the closed-loop response.
project_dir = fileparts(mfilename('fullpath'));
model_dir = fullfile(project_dir, 'simulink');
model_name = 'uav_ip_pid_lqr_closed_loop';
model_file = fullfile(model_dir, [model_name '.slx']);

if ~isfile(model_file)
    error('Model file not found: %s', model_file);
end

addpath(project_dir);
addpath(model_dir);

fprintf('Loading Simulink model: %s\n', model_file);
load_system(model_file);

fprintf('Running simulation...\n');
sim_out = sim(model_name);

[t_vec, x_hist] = read_sim_signal(sim_out.x_sim);
[~, u_hist] = read_sim_signal(sim_out.u_sim);

if size(x_hist, 2) ~= 6
    error('Expected x_sim to have 6 state columns, got %d.', size(x_hist, 2));
end
if size(u_hist, 2) ~= 2
    error('Expected u_sim to have 2 control columns, got %d.', size(u_hist, 2));
end

fprintf('Simulation complete.\n');
fprintf('Final p = %.6f m, final theta = %.6f deg\n', ...
    x_hist(end, 1), rad2deg(x_hist(end, 5)));

plot_time_response(t_vec, x_hist, u_hist);
animate_uav_ip_3d(t_vec, x_hist);

function [time, values] = read_sim_signal(signal_struct)
% Convert Simulink "Structure With Time" output to a time vector and matrix.
time = signal_struct.time;
values = signal_struct.signals.values;

if ndims(values) == 3
    values = squeeze(values);
    if size(values, 1) < size(values, 2)
        values = values.';
    end
end

if isvector(values)
    values = values(:);
end

if size(values, 1) ~= numel(time) && size(values, 2) == numel(time)
    values = values.';
end
end

function plot_time_response(t_vec, x_hist, u_hist)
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
end

function animate_uav_ip_3d(t_vec, x_hist)
L = 0.35;
p_traj = x_hist(:, 1);
phi_traj = x_hist(:, 3);
theta_traj = x_hist(:, 5);
z_pivot = zeros(size(p_traj));
y_pivot = zeros(size(p_traj));

fig = figure('Name', '3D UAV Inverted Pendulum Animation', 'Color', 'w');
ax = axes(fig);
hold(ax, 'on');
grid(ax, 'on');
axis(ax, 'equal');
view(ax, 42, 24);
xlabel(ax, 'X Position [m]');
ylabel(ax, 'Y Position [m]');
zlabel(ax, 'Z Position [m]');
title(ax, '3D UAV-Inverted Pendulum Animation');

body_half_span = 0.22;
body_half_width = 0.10;
rotor_height = 0.015;
axis_padding = 0.45;

xlim(ax, [min(p_traj) - axis_padding, max(p_traj) + axis_padding]);
ylim(ax, [-0.35, 0.35]);
zlim(ax, [-0.45, L + 0.25]);

path_handle = plot3(ax, p_traj(1), y_pivot(1), z_pivot(1), ...
    'Color', [0.15, 0.35, 0.85], 'LineWidth', 1.6);
body_x_handle = plot3(ax, nan, nan, nan, ...
    'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
body_y_handle = plot3(ax, nan, nan, nan, ...
    'Color', [0.05, 0.05, 0.05], 'LineWidth', 2.2);
rotor_handle = scatter3(ax, nan(4, 1), nan(4, 1), nan(4, 1), ...
    42, [0.10, 0.55, 0.70], 'filled');
rod_handle = plot3(ax, nan, nan, nan, ...
    'Color', [0.85, 0.20, 0.10], 'LineWidth', 2.0);
bob_handle = scatter3(ax, nan, nan, nan, ...
    70, [0.95, 0.10, 0.05], 'filled');
pivot_handle = scatter3(ax, nan, nan, nan, ...
    45, [0.05, 0.05, 0.05], 'filled');
target_handle = scatter3(ax, 1.0, 0, 0, ...
    55, [0.15, 0.65, 0.25], 'p', 'filled');

x_limits = xlim(ax);
z_limits = zlim(ax);
info_handle = text(ax, x_limits(1) + 0.05, 0.24, z_limits(2) - 0.08, '', ...
    'FontSize', 10, 'BackgroundColor', 'w', 'Margin', 6, ...
    'EdgeColor', [0.8, 0.8, 0.8]);

legend(ax, [path_handle, body_x_handle, rod_handle, target_handle], ...
    {'UAV path', 'UAV body', 'Pendulum', 'Target'}, 'Location', 'best');

dt_mean = mean(diff(t_vec));
playback_stride = max(1, round(0.01 / dt_mean));
frame_idx = unique([1:playback_stride:numel(t_vec), numel(t_vec)]);

for kk = frame_idx
    if ~isvalid(fig)
        break;
    end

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
    bob = pivot + L * [sin(theta_now), 0, cos(theta_now)];

    set(path_handle, 'XData', p_traj(1:kk), ...
        'YData', y_pivot(1:kk), ...
        'ZData', z_pivot(1:kk));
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
    set(info_handle, 'String', status_text);

    drawnow;
end
end
