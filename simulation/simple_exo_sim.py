"""
Exoskeleton-OS 简易运动学仿真
验证步态检测、导纳控制、PID控制算法的正确性

用法: python simple_exo_sim.py
"""

import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass, field
from typing import List
from collections import deque


# ============================================================================
# 物理模型: 单自由度关节 (膝关节)
# ============================================================================
class JointModel:
    """
    简易关节模型:
      J * θ̈ = τ_motor + τ_human - b * θ̇ - k * (θ - θ_eq)

    J: 转动惯量 (kg·m²)
    b: 粘滞阻尼 (Nm·s/rad)
    k: 被动刚度 (Nm/rad) — 模拟韧带/肌腱的弹性
    θ_eq: 平衡角度 (关节自然状态)
    τ_motor: 电机力矩
    τ_human: 人施加的力矩 (此处用周期性函数模拟行走)
    """

    def __init__(self, J=0.05, b=0.3, k=5.0, theta_eq=0.0):
        self.J = J
        self.b = b
        self.k = k
        self.theta_eq = theta_eq
        self.theta = 0.0
        self.omega = 0.0

    def step(self, tau_motor: float, tau_human: float, dt: float) -> float:
        accel = (tau_motor + tau_human - self.b * self.omega
                 - self.k * (self.theta - self.theta_eq)) / self.J
        self.omega += accel * dt
        self.theta += self.omega * dt
        return self.theta


# ============================================================================
# PID 控制器 (复制固件逻辑)
# ============================================================================
class PIDController:
    def __init__(self, kp=0, ki=0, kd=0, dt=0.001, out_limits=(-1, 1)):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.dt = dt
        self.out_min, self.out_max = out_limits
        self.integral = 0
        self.prev_error = 0
        self.output = 0

    def update(self, error: float) -> float:
        p = self.kp * error
        self.integral += self.ki * error * self.dt
        self.integral = np.clip(self.integral, self.out_min, self.out_max)
        d = self.kd * (error - self.prev_error) / self.dt
        self.prev_error = error
        self.output = np.clip(p + self.integral + d, self.out_min, self.out_max)
        return self.output

    def reset(self):
        self.integral = 0
        self.prev_error = 0


# ============================================================================
# 导纳控制 (复制固件逻辑)
# ============================================================================
class AdmittanceControl:
    def __init__(self, mass=2.0, damping=15.0, stiffness=80.0, max_delta=0.3):
        self.M = mass
        self.B = damping
        self.K = stiffness
        self.max_delta = max_delta
        self.position = 0.0
        self.velocity = 0.0

    def update(self, force: float, dt: float) -> float:
        accel = (force - self.B * self.velocity - self.K * self.position) / self.M
        self.velocity += accel * dt
        self.position += self.velocity * dt
        self.position = np.clip(self.position, -self.max_delta, self.max_delta)
        return self.position

    def reset(self):
        self.position = 0.0
        self.velocity = 0.0


# ============================================================================
# 步态检测 FSM
# ============================================================================
class GaitDetector:
    """
    简化版步态检测: 基于膝关节角度和角速度

    状态:
      0 = STANCE    — 站立/支撑 (角度小,角速度低)
      1 = HEEL_OFF  — 脚跟离地 (角度开始屈曲)
      2 = SWING     — 摆动 (快速屈曲)
      3 = STRIKE    — 触地 (角度回到伸展)

    真实项目中还依赖足底压力和髋关节角度, 此处简化。
    """

    def __init__(self, vel_threshold=1.5, angle_threshold=-0.3):
        self.phase = 0
        self.prev_omega = 0
        self.vel_th = vel_threshold
        self.ang_th = angle_threshold
        self.step_count = 0

    def update(self, theta: float, omega: float) -> int:
        # 状态切换
        if self.phase == 0:  # STANCE
            if omega > self.vel_th:
                self.phase = 1
        elif self.phase == 1:  # HEEL_OFF
            if omega > self.vel_th * 1.5:
                self.phase = 2
        elif self.phase == 2:  # SWING
            if theta > self.ang_th and omega < 0:
                self.phase = 3
                self.step_count += 1
        elif self.phase == 3:  # STRIKE
            if abs(omega) < self.vel_th * 0.5:
                self.phase = 0

        self.prev_omega = omega
        return self.phase


# ============================================================================
# 主仿真循环
# ============================================================================
@dataclass
class SimulationConfig:
    dt: float = 0.001          # 1ms (模拟1kHz控制环)
    duration: float = 5.0      # 5秒
    assist_level: float = 0.5  # 50% 助力

    # PID
    pid_kp: float = 50.0
    pid_ki: float = 2.0
    pid_kd: float = 0.5
    max_torque: float = 40.0   # Nm

    # 导纳
    adm_mass: float = 2.0
    adm_damping: float = 15.0
    adm_stiffness: float = 80.0

    # 关节
    joint_J: float = 0.05
    joint_b: float = 0.3
    joint_k: float = 5.0


@dataclass
class SimResults:
    time: List[float] = field(default_factory=list)
    theta: List[float] = field(default_factory=list)
    omega: List[float] = field(default_factory=list)
    tau_motor: List[float] = field(default_factory=list)
    tau_human: List[float] = field(default_factory=list)
    tau_total: List[float] = field(default_factory=list)
    gait_phase: List[int] = field(default_factory=list)
    adm_offset: List[float] = field(default_factory=list)
    target_pos: List[float] = field(default_factory=list)


def human_torque_pattern(t: float, gait=None) -> float:
    """
    模拟人行走时的净力矩 (无外骨骼辅助)
    近似正弦 + 蹬地脉冲
    """
    freq = 1.2  # Hz (步频)
    base = 5.0 * np.sin(2 * np.pi * freq * t)
    # 蹬地脉冲 (只在 stance 相末尾出现)
    pushoff = 15.0 * np.exp(-0.5 * ((np.fmod(t, 1/freq) - 0.3 / freq) / 0.05)**2)
    return base + pushoff


def desired_trajectory(t: float) -> float:
    """期望的膝关节角度轨迹 (正弦, 模拟行走)"""
    freq = 1.2
    amp = 0.8  # rad (~46°)
    return amp * np.sin(2 * np.pi * freq * t - np.pi/2)


def run_simulation(cfg: SimulationConfig = SimulationConfig()) -> SimResults:
    joint = JointModel(J=cfg.joint_J, b=cfg.joint_b, k=cfg.joint_k)
    pid = PIDController(cfg.pid_kp, cfg.pid_ki, cfg.pid_kd, cfg.dt,
                        out_limits=(-cfg.max_torque, cfg.max_torque))
    adm = AdmittanceControl(cfg.adm_mass, cfg.adm_damping, cfg.adm_stiffness)
    gait = GaitDetector()
    result = SimResults()

    N = int(cfg.duration / cfg.dt)

    for i in range(N):
        t = i * cfg.dt

        # 1. 传感器读取 (模拟)
        theta = joint.theta
        omega = joint.omega
        tau_human = human_torque_pattern(t)

        # 2. 导纳控制 (模拟交互力 = 人的力矩)
        interaction = (tau_human - joint.k * theta) * 0.1  # 简化
        adm_offset = adm.update(interaction, cfg.dt)

        # 3. 步态检测
        phase = gait.update(theta, omega)

        # 4. 期望轨迹 + 导纳修正
        theta_desired = desired_trajectory(t) + adm_offset

        # 5. 步态前馈力矩
        tau_feedforward = 0
        if phase == 0:   # STANCE
            tau_feedforward = cfg.max_torque * 0.3 * cfg.assist_level
        elif phase == 2:  # SWING
            tau_feedforward = cfg.max_torque * 0.05 * cfg.assist_level
        elif phase == 1:  # HEEL_OFF
            tau_feedforward = cfg.max_torque * 0.6 * cfg.assist_level
        elif phase == 3:  # STRIKE
            tau_feedforward = cfg.max_torque * 0.45 * cfg.assist_level

        # 6. PID 位置控制
        pos_error = theta_desired - theta
        tau_pid = pid.update(pos_error)

        # 7. 总力矩
        tau_motor = tau_pid + tau_feedforward

        # 8. 更新关节
        joint.step(tau_motor, tau_human, cfg.dt)

        # 9. 记录数据 (降采样到100Hz)
        if i % 10 == 0:
            result.time.append(t)
            result.theta.append(theta)
            result.omega.append(omega)
            result.tau_motor.append(tau_motor)
            result.tau_human.append(tau_human)
            result.tau_total.append(tau_motor + tau_human)
            result.gait_phase.append(phase)
            result.adm_offset.append(adm_offset)
            result.target_pos.append(theta_desired)

    return result


def plot_results(results: SimResults):
    fig, axes = plt.subplots(5, 1, figsize=(14, 12), sharex=True)
    fig.suptitle("Exoskeleton-OS Simulation: Knee Joint Control", fontsize=14)

    # 角度
    axes[0].plot(results.time, results.theta, label="Actual", linewidth=1)
    axes[0].plot(results.time, results.target_pos, label="Target", linewidth=1, alpha=0.7, linestyle="--")
    axes[0].set_ylabel("Angle (rad)")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    # 角速度
    axes[1].plot(results.time, results.omega, color="green", linewidth=1)
    axes[1].set_ylabel("Velocity (rad/s)")
    axes[1].grid(True, alpha=0.3)

    # 力矩
    axes[2].plot(results.time, results.tau_motor, label="Motor", linewidth=1)
    axes[2].plot(results.time, results.tau_human, label="Human", linewidth=1, alpha=0.7)
    axes[2].set_ylabel("Torque (Nm)")
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    # 导纳偏移
    axes[3].plot(results.time, results.adm_offset, color="purple", linewidth=1)
    axes[3].set_ylabel("Admittance Offset (rad)")
    axes[3].axhline(y=0, color="gray", linestyle="--", alpha=0.5)
    axes[3].grid(True, alpha=0.3)

    # 步态相位
    axes[4].fill_between(results.time, results.gait_phase, step="mid", alpha=0.4)
    axes[4].set_ylabel("Gait Phase")
    axes[4].set_xlabel("Time (s)")
    axes[4].set_yticks([0, 1, 2, 3])
    axes[4].set_yticklabels(["STANCE", "HEEL_OFF", "SWING", "STRIKE"])
    axes[4].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig("simulation_output.png", dpi=150, bbox_inches="tight")
    print("\nPlot saved to simulation_output.png")
    plt.show()


def print_stats(results: SimResults):
    t = np.array(results.time)
    theta = np.array(results.theta)
    tau_motor = np.array(results.tau_motor)
    tau_human = np.array(results.tau_human)
    omega = np.array(results.omega)

    print("\n=== Simulation Statistics ===")
    print(f"Duration: {t[-1]:.1f} s")
    print(f"Angle range: [{theta.min():.2f}, {theta.max():.2f}] rad")
    print(f"Angle RMS error: {np.std(theta - np.array(results.target_pos)):.4f} rad")
    print(f"Max motor torque: {np.max(np.abs(tau_motor)):.1f} Nm")
    print(f"Avg motor torque: {np.mean(np.abs(tau_motor)):.1f} Nm")
    print(f"Avg human torque: {np.mean(np.abs(tau_human)):.1f} Nm")
    print(f"Assistance ratio: {np.mean(np.abs(tau_motor)) / (np.mean(np.abs(tau_motor)) + np.mean(np.abs(tau_human)) + 1e-6) * 100:.1f}%")
    print(f"Max velocity: {np.max(np.abs(omega)):.2f} rad/s")
    print(f"Steps: {results.gait_phase.count(3)}")


if __name__ == "__main__":
    print("Exoskeleton-OS Simulation")
    print("=" * 40)

    cfg = SimulationConfig(
        dt=0.001,
        duration=5.0,
        assist_level=0.5,
        pid_kp=50.0,
        pid_ki=2.0,
        pid_kd=0.5,
        max_torque=40.0,
    )

    results = run_simulation(cfg)
    print_stats(results)

    try:
        plot_results(results)
    except Exception as e:
        print(f"\nPlot display failed (headless mode?): {e}")
        print("Simulation data is available in 'results' variable.")
