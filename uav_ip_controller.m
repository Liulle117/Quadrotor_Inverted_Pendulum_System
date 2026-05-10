function [u, debug_info] = uav_ip_controller(x_desired, x_actual, params)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：级联 PID + LQR 控制器，用于耦合 X/Y 的 UAV 倒立摆系统。
% 输入：
%   x_desired - 期望位置/参考（结构体或向量）
%   x_actual  - 当前系统状态向量，格式为 [px; vx; y; vy; z; vz; pitch; pitch_rate; roll; roll_rate; theta_x; qx; theta_y; qy]
%   params    - 控制器及模型参数结构体
% 输出：
%   u          - 控制输入向量 [T; tau_pitch; tau_roll]
%   debug_info - 调试信息结构体，包含中间量和饱和信息
% 作者：刘乐乐
% 日期：2026-05-02
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

persistent x_pid_int x_v_ref_cmd y_pid_int y_v_ref_cmd z_pid_int lqr_K is_init

if isempty(is_init)
    is_init = false;
end

if isfield(params, 'controller') && isfield(params.controller, 'reset') && params.controller.reset
    is_init = false;
end

if ~is_init
    x_pid_int = 0;
    y_pid_int = 0;
    z_pid_int = 0;
    x_v_ref_cmd = 0;
    y_v_ref_cmd = 0;
    if isfield(params, 'lqr') && isfield(params.lqr, 'K') && ~isempty(params.lqr.K)
        lqr_K = params.lqr.K;
    else
        [A, B] = uav_ip_linearize(params);
        lqr_K = lqr(A, B, params.lqr.Q, params.lqr.R);
    end
    is_init = true;
end

[x_ref, y_ref, z_ref] = parse_reference(x_desired);

px = x_actual(1);
vx = x_actual(2);
y = x_actual(3);
vy = x_actual(4);
z = x_actual(5);
vz = x_actual(6);
pitch = x_actual(7);
pitch_rate = x_actual(8);
roll = x_actual(9);
roll_rate = x_actual(10);
theta_x = x_actual(11);
qx = x_actual(12);
theta_y = x_actual(13);
qy = x_actual(14);

[x_v_ref, x_v_ref_raw, x_pid_int, x_terms, x_sat_flag] = axis_pid( ...
    x_ref, px, vx, x_pid_int, x_v_ref_cmd, params.pid_x, params);
x_v_ref_cmd = x_v_ref;

[y_v_ref, y_v_ref_raw, y_pid_int, y_terms, y_sat_flag] = axis_pid( ...
    y_ref, y, vy, y_pid_int, y_v_ref_cmd, params.pid_y, params);
y_v_ref_cmd = y_v_ref;

xi_x = [px - x_ref; vx - x_v_ref; pitch; pitch_rate; theta_x; qx];
tau_pitch_unsat = -lqr_K * xi_x;
tau_pitch = min(max(tau_pitch_unsat, -params.sat.tau_max), params.sat.tau_max);

xi_y = [y - y_ref; vy - y_v_ref; roll; roll_rate; theta_y; qy];
tau_roll_unsat = -lqr_K * xi_y;
tau_roll = min(max(tau_roll_unsat, -params.sat.tau_max), params.sat.tau_max);

z_err = z_ref - z;
z_err_dot = -vz;
z_acc_raw = params.pid_z.Kp * z_err + params.pid_z.Ki * z_pid_int + params.pid_z.Kd * z_err_dot;
z_acc_cmd = min(max(z_acc_raw, -params.sat.z_acc_max), params.sat.z_acc_max);
if abs(params.pid_z.Ki) > eps
    z_int_dot = z_err + params.pid_z.Kaw * (z_acc_cmd - z_acc_raw) / params.pid_z.Ki;
else
    z_int_dot = z_err;
end
z_pid_int = z_pid_int + params.sim.dt * z_int_dot;

T_nom = (params.M + params.m) * (params.g + z_acc_cmd) / max(cos(pitch) * cos(roll), 0.2);
T_cmd = min(max(T_nom, params.sat.T_min), params.sat.T_max);

u = [T_cmd; tau_pitch; tau_roll];

sat_tokens = strings(0, 1);
if x_sat_flag ~= "None"
    sat_tokens(end+1, 1) = "X" + x_sat_flag; %#ok<AGROW>
end
if y_sat_flag ~= "None"
    sat_tokens(end+1, 1) = "Y" + y_sat_flag; %#ok<AGROW>
end
if abs(tau_pitch - tau_pitch_unsat) > 1e-12
    sat_tokens(end+1, 1) = "PitchTauSat"; %#ok<AGROW>
end
if abs(tau_roll - tau_roll_unsat) > 1e-12
    sat_tokens(end+1, 1) = "RollTauSat"; %#ok<AGROW>
end
if abs(T_cmd - T_nom) > 1e-12
    sat_tokens(end+1, 1) = "TSat"; %#ok<AGROW>
end

if isempty(sat_tokens)
    sat_summary = "None";
else
    sat_summary = strjoin(sat_tokens, ",");
end

debug_info = struct();
debug_info.pos_err = x_ref - px;
debug_info.y_err = y_ref - y;
debug_info.z_err = z_err;
debug_info.pend_angle_deg = rad2deg(theta_x);
debug_info.pend_y_angle_deg = rad2deg(theta_y);
debug_info.v_ref = x_v_ref;
debug_info.v_ref_raw = x_v_ref_raw;
debug_info.pid_integral = x_pid_int;
debug_info.y_v_ref = y_v_ref;
debug_info.y_v_ref_raw = y_v_ref_raw;
debug_info.y_pid_integral = y_pid_int;
debug_info.z_pid_integral = z_pid_int;
debug_info.z_acc_cmd = z_acc_cmd;
debug_info.x_pid_terms = x_terms;
debug_info.y_pid_terms = y_terms;
debug_info.lqr_state = xi_x;
debug_info.lqr_state_y = xi_y;
debug_info.lqr_K = lqr_K;
debug_info.lqr_contrib = -(lqr_K(:) .* xi_x(:));
debug_info.lqr_contrib_y = -(lqr_K(:) .* xi_y(:));
debug_info.tau_unsat = tau_pitch_unsat;
debug_info.tau_pitch = tau_pitch;
debug_info.tau_roll_unsat = tau_roll_unsat;
debug_info.tau_roll = tau_roll;
debug_info.Fy_unsat = tau_roll_unsat;
debug_info.Fy = tau_roll;
debug_info.saturation = sat_summary;
end

function [ref_x, ref_y, ref_z] = parse_reference(x_desired)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：解析参考输入，兼容结构体和向量格式
% 输入：
%   x_desired - 期望参考，可为结构体（含字段 x/p, y, z）或向量
% 输出：
%   ref_x, ref_y, ref_z - 分别返回 x, y, z 的参考值
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if isstruct(x_desired)
    if isfield(x_desired, 'x')
        ref_x = x_desired.x;
    elseif isfield(x_desired, 'p')
        ref_x = x_desired.p;
    else
        ref_x = 0;
    end
    if isfield(x_desired, 'y')
        ref_y = x_desired.y;
    else
        ref_y = 0;
    end
    if isfield(x_desired, 'z')
        ref_z = x_desired.z;
    else
        ref_z = 0;
    end
else
    ref_x = x_desired(1);
    if numel(x_desired) >= 2
        ref_y = x_desired(2);
    else
        ref_y = 0;
    end
    if numel(x_desired) >= 3
        ref_z = x_desired(3);
    else
        ref_z = 0;
    end
end
end

function [v_ref, v_ref_raw, pid_int_next, terms, sat_flag] = axis_pid(ref, pos, vel, pid_int, v_ref_prev, gains, params)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 功能：单轴位置到速度参考的 PID 控制器（带反向积分修正和速率/幅值饱和）
% 输入：
%   ref       - 位置参考
%   pos       - 当前位置信息
%   vel       - 当前速度信息
%   pid_int   - 当前积分器状态
%   v_ref_prev- 上一步输出的速度参考
%   gains     - PID 增益结构体（Kp, Ki, Kd, 可选 Kaw）
%   params    - 全局参数结构体（包含 sim.dt 和 sat 限制）
% 输出：
%   v_ref        - 饱和并限速后的速度参考
%   v_ref_raw    - 未限幅的速度参考
%   pid_int_next - 更新后的积分器状态
%   terms        - 各 PID 项及中间量数组
%   sat_flag     - 饱和标志（"VRefSat" / "VRefRate" / "None"）
% 作者：刘乐乐
% 日期：2026-04-25
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
dt = params.sim.dt;
pos_err = ref - pos;
pos_err_dot = -vel;

p_term = gains.Kp * pos_err;
i_term = gains.Ki * pid_int;
d_term = gains.Kd * pos_err_dot;
v_ref_raw = p_term + i_term + d_term;

v_ref_sat = min(max(v_ref_raw, -params.sat.v_ref_max), params.sat.v_ref_max);
v_step_max = params.sat.v_ref_rate * dt;
v_ref = v_ref_prev + min(max(v_ref_sat - v_ref_prev, -v_step_max), v_step_max);

if abs(gains.Ki) > eps && isfield(gains, 'Kaw')
    pid_int_dot = pos_err + gains.Kaw * (v_ref - v_ref_raw) / gains.Ki;
else
    pid_int_dot = pos_err;
end
pid_int_next = pid_int + dt * pid_int_dot;
terms = [pos_err, p_term, gains.Ki * pid_int_next, d_term, v_ref_raw, v_ref];

if abs(v_ref_sat - v_ref_raw) > 1e-12
    sat_flag = "VRefSat";
elseif abs(v_ref - v_ref_sat) > 1e-12
    sat_flag = "VRefRate";
else
    sat_flag = "None";
end
end
