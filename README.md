# 四旋翼无人机倒立摆系统仿真与控制

## 📋 项目概述

本项目实现了一个**四旋翼无人机（UAV）配合球形倒立摆系统**的完整仿真与控制框架。系统采用**级联PID + LQR控制器**的设计方法，能够在复杂的耦合动力学环境中稳定控制摆杆和无人机的运动。

### 核心特性
- ✅ 完整的3D非线性动力学模型（UAV + 倒立摆耦合系统）
- ✅ 级联控制架构（外环位置PID + 内环姿态LQR）
- ✅ 高保真MATLAB数值仿真（RK4积分）
- ✅ Simulink模型支持，可用于实时硬件验证
- ✅ 系统线性化与稳定性分析
- ✅ 仿真结果可视化与性能评估

---

## 🏗️ 项目结构

```
Quadrotor_Inverted_Pendulum_System/
├── main.m                              # 主仿真入口脚本
├── run_uav_main.m                      # 仿真运行脚本
├── uav_ip_controller.m                 # 级联PID + LQR控制器
├── uav_ip_dynamics.m                   # 系统动力学方程（3D耦合模型）
├── uav_ip_default_params.m             # 默认参数与配置
├── uav_ip_linearize.m                  # 系统线性化（用于LQR设计）
├── visualize_uav_results.m             # 仿真结果可视化
├── a.m                                 # 辅助脚本
│
└── simulink/                           # Simulink模型文件夹
    ├── uav_ip_pid_lqr_closed_loop.slx  # 闭环控制Simulink模型
    ├── uav_ip_speedgoat_udp_closed_loop.slx  # 硬件在环（HIL）模型
    └── uav_ip_speedgoat_udp_closed_loop_sg_rtw/  # 实时代码生成目录

```

---

## 🎯 系统模型

### 状态向量 (14维)
```
x = [px, vx, y, vy, z, vz, pitch, pitch_rate, roll, roll_rate, θₓ, q̇ₓ, θᵧ, q̇ᵧ]
```

其中：
- **px, y, z**: UAV在大地坐标系下的位置
- **vx, vy, vz**: UAV的速度
- **pitch, roll**: UAV的俯仰与横滚角
- **pitch_rate, roll_rate**: 角速度
- **θₓ, θᵧ**: 倒立摆在X/Y平面的倾角
- **q̇ₓ, q̇ᵧ**: 倒立摆角速度

### 控制输入 (3维)
```
u = [T, τ_pitch, τ_roll]
```
- **T**: 无人机推力
- **τ_pitch, τ_roll**: 俯仰与横滚力矩

### 动力学特点
- 🔗 **耦合性**: X/Y轴间存在摆杆耦合
- 🌪️ **扰动模型**: 包含周期性风扰动与力矩干扰
- 📐 **小角近似**: 在合理范围内应用小角假设简化计算
- ⚖️ **非线性**: 完整的非线性动力学方程，未做简化

---

## 🎮 控制设计

### 控制架构
```
位置误差 → 外环PID → 速度参考
                ↓
              速度误差 → 内环PID → 加速度命令
                              ↓
                          姿态参考 → LQR → 控制输入
```

### 控制器类型

#### 1. **外环PID控制器** (位置层级)
- X轴位置PID: Kp=0.35, Ki=0.04, Kd=0.08
- Y轴位置PID: 对称配置
- Z轴高度PID: 独立调参
- **功能**: 生成慢变化的速度参考信号

#### 2. **内环PID控制器** (速度层级)
- X轴速度PID: Kp=2.5, Ki=0.3, Kd=0.15
- Y轴速度PID: 对称配置
- Z轴加速度控制
- **功能**: 跟踪速度参考，输出姿态指令

#### 3. **LQR控制器** (姿态层级)
- **状态**: 倾角及角速度
- **目标函数**: 最小化 J = ∫(x'Qx + u'Ru)dt
- **参数**:
  - Q = diag([5, 1, 5, 1]) （倾角权重高于角速度）
  - R = diag([0.5, 0.5])

---

## 🚀 快速开始

### 环境要求
- MATLAB R2020b 或更新版本
- Control System Toolbox
- Optimization Toolbox
- Simulink（可选，用于硬件验证）

### 基本仿真步骤

#### 1. **打开MATLAB**
```matlab
cd 'd:\Project\GitHub\'
```

#### 2. **运行主仿真**
```matlab
main
```
这将执行完整的50秒闭环仿真，包括：
- 系统初始化
- 控制器重置
- RK4数值积分
- 实时日志记录
- 自动结果可视化

#### 3. **查看结果**
运行后自动生成：
- 轨迹图（位置、速度）
- 姿态角演化
- 摆杆倾角历史
- 控制输入变化
- 性能指标（跟踪误差、稳定时间）

### 参数调整

编辑 `uav_ip_default_params.m` 文件：

```matlab
% 物理参数
params.M = 1.2;         % UAV质量 [kg]
params.m = 0.2;         % 摆杆质量 [kg]
params.L = 0.35;        % 摆杆长度 [m]

% PID增益（外环）
params.pid_x.Kp = 0.35;  % 可调
params.pid_x.Ki = 0.04;
params.pid_x.Kd = 0.08;

% LQR权重
params.lqr.Q = diag([5, 1, 5, 1]);   % 状态权重
params.lqr.R = diag([0.5, 0.5]);     % 输入权重

% 仿真参数
params.sim.dt = 0.002;   % 积分步长 [s]
params.sim.T_end = 50.0; % 仿真时长 [s]
```

### 启用噪声与扰动

```matlab
% 在 uav_ip_default_params.m 中
params.noise.enable = true;      % 启用传感器噪声
params.noise.seed = 42;          % 随机种子（可重复）
params.noise.std_pos = 0.01;     % 位置噪声标差 [m]
params.noise.std_vel = 0.02;     % 速度噪声标差 [m/s]
params.noise.std_angle = 0.005;  % 角度噪声标差 [rad]
```

---

## 📊 仿真结果示例

### 典型性能指标
- **位置跟踪误差**: < 0.05 m
- **角度稳定范围**: ±0.1 rad
- **摆杆稳定时间**: ~8 秒
- **计算时间**: 50秒仿真约2-3秒（i7处理器）

### 输出文件
每次运行自动生成：
- `simulation_log_yyyymmdd_HHMMSS.txt`: 详细日志
- 图表输出：轨迹、姿态、控制输入

---

## 🔧 Simulink硬件在环（HIL）

### 构建实时代码
```matlab
% 1. 在Simulink中打开模型
open('simulink/uav_ip_speedgoat_udp_closed_loop.slx')

% 2. 配置Speedgoat目标
% Model Settings → Code Generation → 选择"Speedgoat Real-Time Target"

% 3. 编译与上传
slbuild('uav_ip_speedgoat_udp_closed_loop')

% 4. UDP通信
% 预配置IP地址用于与实际硬件通信
```

---

## 🧮 数学基础

### 线性化与LQR设计

在平衡点 (x_eq, u_eq) 处线性化：
$$\dot{\delta x} = A\delta x + B\delta u$$

其中：
- **A**: 状态转移矩阵（14×14）
- **B**: 输入矩阵（14×3）

LQR最优控制器：
$$u^* = -Kx, \quad K = R^{-1}B^TP$$

其中P满足代数Riccati方程。详见 `uav_ip_linearize.m`。

### 动力学方程推导

**X轴动力学** (以Y轴为例对称)：
$$\ddot{x} = \frac{F_x - mg\sin\theta_x\cos\theta_x + mL\dot{q}_x^2\sin\theta_x}{M + m\sin^2\theta_x}$$

**倾角动力学**:
$$\ddot{\theta}_x = \frac{(M+m)\ddot{x}\sin\theta_x + mg\sin\theta_x - mL\dot{q}_x^2\sin\theta_x\cos\theta_x}{mL}$$

完整推导见 `uav_ip_dynamics.m` 代码注释。

---

## 🐛 故障排除

### 问题1: 仿真不稳定（发散）
**原因**: 控制器增益过大或初值不合理
**解决**:
1. 减小PID增益（特别是Ki）
2. 检查初始状态 `x0` 是否在合理范围
3. 减小积分步长 `dt`

```matlab
params.pid_x.Ki = 0.02;  % 降低积分增益
params.sim.dt = 0.001;   % 缩小步长
```

### 问题2: 摆杆无法稳定
**原因**: LQR权重配置不当
**解决**: 增加状态权重矩阵Q的倾角项
```matlab
params.lqr.Q = diag([8, 1, 8, 1]);  % 增加倾角权重
```

### 问题3: 计算耗时过长
**原因**: 仿真时长过长或dt过小
**解决**:
```matlab
params.sim.T_end = 20.0;  % 缩短仿真时间
params.sim.dt = 0.002;    % 适当增大步长（保证精度）
```

---

## 📚 文件说明

| 文件 | 功能 | 关键变量 |
|------|------|--------|
| `main.m` | 主仿真循环 | `x_hist`, `u_hist`, `t_vec` |
| `uav_ip_dynamics.m` | 动力学方程 | `dx` (14维导数向量) |
| `uav_ip_controller.m` | 控制器实现 | `lqr_K`, PID积分项 |
| `uav_ip_default_params.m` | 参数配置 | 所有可调参数 |
| `uav_ip_linearize.m` | 线性化矩阵 | `A`, `B` 矩阵 |
| `visualize_uav_results.m` | 结果可视化 | 图表生成 |

---

## 🎓 参考资源

- [四旋翼无人机控制综述](https://arxiv.org)
- [LQR控制理论](https://en.wikipedia.org/wiki/Linear%E2%80%93quadratic_regulator)
- [倒立摆经典控制问题](https://ctms.engin.umich.edu)
- MATLAB Control System Toolbox文档

---

## 📝 作者

**刘乐乐**  
项目开始日期: 2026-04-25  
最后更新: 2026-05-10

---

## 📄 许可证

本项目采用 **MIT许可证**。详见 [LICENSE](LICENSE) 文件。

---

## 🤝 贡献

欢迎提交Issue和Pull Request！

---

## 📧 联系方式

如有问题，请通过以下方式联系：
- GitHub Issues: [创建新Issue](https://github.com/Liulle117/Quadrotor_Inverted_Pendulum_System/issues)

---

## ⚠️ 免责声明

本项目为学术研究用途。在实际硬件上应用前，请确保充分验证和安全评估。

---

**感谢使用本项目！** 🚀

