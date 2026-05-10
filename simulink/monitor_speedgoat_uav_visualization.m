function log = monitor_speedgoat_uav_visualization(duration_s, sample_period_s)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：实时可视化 Speedgoat 上运行的 UDP HIL UAV 模型
% 说明：在宿主机上运行本函数，目标 Speedgoat 上需已加载并运行 uav_ip_speedgoat_udp_closed_loop
% 输入：
%   duration_s      - 可视化持续时长（秒），默认 30
%   sample_period_s - 刷新间隔（秒），默认 0.05
% 输出：
%   log - 记录结构体，包含时间、状态、控制输入和 UDP 长度
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

if nargin < 1 || isempty(duration_s)
    duration_s = 30;
end
if nargin < 2 || isempty(sample_period_s)
    sample_period_s = 0.05;
end

model = 'uav_ip_speedgoat_udp_closed_loop';
model_file = [model '.mldatx'];
x_ref = 1.0;
y_ref = 0.4;
z_ref = 0.25;
x_signal_sources = { ...
    [model '/Hold Valid x'], 1; ...
    [model '/Plant State Integrator'], 1};
u_signal_sources = { ...
    [model '/Hold Valid u'], 1; ...
    [model '/Unpack u'], 1};
len_signal_sources = { ...
    [model '/udp_len_copy'], 1; ...
    [model '/udp_rx_lengths'], 1};

tg = slrealtime;
if ~tg.isConnected
    connect(tg);
end

if ~isLoaded(tg, model)
    if ~isfile(model_file)
        error('Cannot find %s. Run slbuild(''%s'') first.', model_file, model);
    end
    fprintf('Loading %s to target...\n', model);
    load(tg, model);
    pause(1.0);
end

if ~isRunning(tg, model)
    fprintf('Starting %s on target...\n', model);
    start(tg);
    pause(1.0);
end

if ~isLoaded(tg, model)
    error('The target reports that %s is not loaded. Run load(tg, ''%s'') and check for errors.', model, model);
end

if ~isRunning(tg, model)
    error('The target reports that %s is loaded but not running. Run start(tg) and check for errors.', model);
end

fprintf('Target status: %s\n', tg.status);
fprintf('Visualizing for %.1f s. Close the figure window to stop monitoring.\n', duration_s);

fig = figure('Name', 'Speedgoat UAV-IP Real-Time Dashboard', 'Color', 'w');
fig.Position(3:4) = [1320, 760];
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax3d = nexttile(layout, 1, [2 1]);
hold(ax3d, 'on');
grid(ax3d, 'on');
axis(ax3d, 'equal');
view(ax3d, 42, 24);
xlabel(ax3d, 'X [m]');
ylabel(ax3d, 'Y [m]');
zlabel(ax3d, 'Z [m]');
title(ax3d, 'UAV + Inverted Pendulum');
xlim(ax3d, [-0.4, 1.4]);
ylim(ax3d, [-0.55, 0.75]);
zlim(ax3d, [-0.25, 0.95]);
plot3(ax3d, [x_ref x_ref], [-0.45 0.65], [z_ref z_ref], ':', 'Color', [0.20, 0.65, 0.25], 'LineWidth', 1.2);

path_handle = plot3(ax3d, nan, nan, nan, 'LineWidth', 1.4, 'Color', [0.10, 0.35, 0.85]);
tail_handle = scatter3(ax3d, nan, nan, nan, 15, nan, 'filled');
body_x_handle = plot3(ax3d, nan, nan, nan, 'LineWidth', 2.4, 'Color', [0.05, 0.05, 0.05]);
body_y_handle = plot3(ax3d, nan, nan, nan, 'LineWidth', 2.4, 'Color', [0.05, 0.05, 0.05]);
rod_handle = plot3(ax3d, nan, nan, nan, 'LineWidth', 2.0, 'Color', [0.85, 0.20, 0.10]);
rotor_handle = scatter3(ax3d, nan(4, 1), nan(4, 1), nan(4, 1), 48, [0.10, 0.55, 0.70], 'filled');
bob_handle = scatter3(ax3d, nan, nan, nan, 76, [0.95, 0.10, 0.05], 'filled');
target_handle = scatter3(ax3d, x_ref, y_ref, z_ref, 80, [0.15, 0.65, 0.25], 'p', 'filled');
legend(ax3d, [path_handle, body_x_handle, rod_handle, target_handle], ...
    {'Position path', 'UAV body', 'Pendulum', 'Reference'}, 'Location', 'northoutside');

ax_state = nexttile(layout, 2);
hold(ax_state, 'on');
grid(ax_state, 'on');
title(ax_state, 'Position');
xlabel(ax_state, 'Time [s]');
ylabel(ax_state, 'Position [m]');
x_line = animatedline(ax_state, 'Color', [0.10, 0.35, 0.85], 'LineWidth', 1.3);
y_line = animatedline(ax_state, 'Color', [0.15, 0.55, 0.25], 'LineWidth', 1.3);
z_line = animatedline(ax_state, 'Color', [0.75, 0.35, 0.05], 'LineWidth', 1.3);
yline(ax_state, x_ref, '--', 'x ref', 'Color', [0.10, 0.35, 0.85]);
yline(ax_state, y_ref, '--', 'y ref', 'Color', [0.15, 0.55, 0.25]);
yline(ax_state, z_ref, '--', 'z ref', 'Color', [0.75, 0.35, 0.05]);
legend(ax_state, {'x', 'y', 'z', 'x ref', 'y ref', 'z ref'}, 'Location', 'best');

ax_velocity = nexttile(layout, 4);
hold(ax_velocity, 'on');
grid(ax_velocity, 'on');
title(ax_velocity, 'Pendulum Angle');
xlabel(ax_velocity, 'Time [s]');
ylabel(ax_velocity, 'Angle [deg]');
theta_x_line = animatedline(ax_velocity, 'Color', [0.85, 0.20, 0.10], 'LineWidth', 1.2);
theta_y_line = animatedline(ax_velocity, 'Color', [0.10, 0.50, 0.75], 'LineWidth', 1.2);
yline(ax_velocity, 0, ':', 'Color', [0.25, 0.25, 0.25]);
legend(ax_velocity, {'theta x', 'theta y'}, 'Location', 'best');

log.t = [];
log.x = [];
log.u = [];
log.udp_len = [];

body_half_span = 0.22;
body_half_width = 0.10;
pendulum_length = 0.35;
tail_count = 120;
t0 = tic;

while isvalid(fig)
    elapsed = toc(t0);
    if elapsed > duration_s
        break;
    end

    try
        x = double(read_first_signal(tg, x_signal_sources));
        u = double(read_first_signal(tg, u_signal_sources));
        udp_len = double(read_first_signal(tg, len_signal_sources));
    catch ME
        error(ME.identifier, ['无法读取目标信号。请确认应用已加载并在目标上运行:', newline, ...
            '  tg = slrealtime; connect(tg); isLoaded(tg, ''%s''); isRunning(tg, ''%s'')', newline, ...
            '原始错误: %s'], model, model, ME.message);
    end

    x = x(:);
    u = u(:);
    udp_len = pad_udp_len(udp_len(:), 2);
    if numel(x) < 14 || numel(u) < 3
        warning('Unexpected signal dimensions: numel(x)=%d, numel(u)=%d.', numel(x), numel(u));
        pause(sample_period_s);
        continue;
    end

    log.t(end + 1, 1) = elapsed;
    log.x(end + 1, :) = x(1:14).';
    log.u(end + 1, :) = u(1:3).';
    log.udp_len(end + 1, :) = udp_len(:).';

    px = x(1);
    py = x(3);
    pz = x(5);
    pitch = x(7);
    roll = x(9);
    theta_x = x(11);
    theta_y = x(13);

    pivot = [px, py, pz];
    body_x = [cos(pitch), 0, sin(pitch)];
    body_y = [0, cos(roll), sin(roll)];
    arm_x = body_half_span * body_x;
    arm_y = body_half_width * body_y;
    rotor_centers = [pivot + arm_x;
                     pivot - arm_x;
                     pivot + arm_y;
                     pivot - arm_y];
    bob = pivot + pendulum_length * [sin(theta_x), sin(theta_y), cos(theta_x) * cos(theta_y)];

    tail_start = max(1, size(log.x, 1) - tail_count + 1);
    tail_x = log.x(tail_start:end, 1);
    tail_y = log.x(tail_start:end, 3);
    tail_z = log.x(tail_start:end, 5);
    tail_alpha = linspace(0.15, 0.95, numel(tail_x)).';

    set(path_handle, 'XData', log.x(:, 1), 'YData', log.x(:, 3), 'ZData', log.x(:, 5));
    set(tail_handle, 'XData', tail_x, 'YData', tail_y, 'ZData', tail_z, ...
        'CData', tail_alpha);
    set(body_x_handle, ...
        'XData', [pivot(1) - arm_x(1), pivot(1) + arm_x(1)], ...
        'YData', [pivot(2) - arm_x(2), pivot(2) + arm_x(2)], ...
        'ZData', [pivot(3) - arm_x(3), pivot(3) + arm_x(3)]);
    set(body_y_handle, ...
        'XData', [pivot(1) - arm_y(1), pivot(1) + arm_y(1)], ...
        'YData', [pivot(2) - arm_y(2), pivot(2) + arm_y(2)], ...
        'ZData', [pivot(3) - arm_y(3), pivot(3) + arm_y(3)]);
    set(rotor_handle, 'XData', rotor_centers(:, 1), 'YData', rotor_centers(:, 2), 'ZData', rotor_centers(:, 3));
    set(rod_handle, 'XData', [pivot(1), bob(1)], 'YData', [pivot(2), bob(2)], 'ZData', [pivot(3), bob(3)]);
    set(bob_handle, 'XData', bob(1), 'YData', bob(2), 'ZData', bob(3));

    addpoints(x_line, elapsed, px);
    addpoints(y_line, elapsed, py);
    addpoints(z_line, elapsed, pz);
    addpoints(theta_x_line, elapsed, rad2deg(theta_x));
    addpoints(theta_y_line, elapsed, rad2deg(theta_y));

    title(ax3d, sprintf('p=[%.3f %.3f %.3f] m, theta=[%.2f %.2f] deg', ...
        px, py, pz, rad2deg(theta_x), rad2deg(theta_y)));

    drawnow limitrate;
    pause(sample_period_s);
end

assignin('base', 'speedgoat_uav_visualization_log', log);
fprintf('Visualization finished. Logged %d samples to speedgoat_uav_visualization_log.\n', numel(log.t));
end

function value = read_first_signal(tg, sources)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：从一组候选信号源中读取第一个可用信号
% 输入：
%   tg      - Speedgoat 目标对象
%   sources - 候选信号源 cell 数组，每行 {block_path, port_index}
% 输出：
%   value - 读取到的信号值（当找到第一个可读信号时返回）
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
messages = strings(size(sources, 1), 1);
for idx = 1:size(sources, 1)
    block_path = sources{idx, 1};
    port_index = sources{idx, 2};
    try
        value = getsignal(tg, block_path, port_index);
        return;
    catch ME
        messages(idx) = sprintf('%s:%d -> %s', block_path, port_index, ME.message);
    end
end

error('monitor_speedgoat_uav_visualization:SignalReadFailed', ...
    'All candidate signal reads failed:%s%s', newline, strjoin(messages, newline));
end

function udp_len = pad_udp_len(udp_len, n)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：填充或截断 UDP 长度向量，保证长度为 n
% 输入：
%   udp_len - 原始 UDP 长度向量（可能为空或短于 n）
%   n       - 期望长度
% 输出：
%   udp_len - 长度调整后的列向量，长度为 n
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if isempty(udp_len)
    udp_len = zeros(n, 1);
elseif numel(udp_len) < n
    udp_len(end + 1:n, 1) = 0;
else
    udp_len = udp_len(1:n);
end
end
