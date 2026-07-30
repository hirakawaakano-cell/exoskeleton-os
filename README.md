# Exoskeleton-OS

面向运动辅助的开源动力外骨骼系统 —— 传感器感知人体运动意图 → 电机实时补偿驱动力矩。

## 系统架构

```
┌─────────────────────────────────────────────────────────┐
│                    上位机 (PC/App)                        │
│               参数配置 / 数据可视化 / 远程监控               │
└────────────────────┬────────────────────────────────────┘
                     │ BLE / WiFi / USB
┌────────────────────▼────────────────────────────────────┐
│              主控节点 (Master MCU: STM32H7)               │
│   ┌──────────┐  ┌──────────┐  ┌────────────────────┐   │
│   │ 步态检测  │  │ 力位混合  │  │  安全状态机         │   │
│   │ Gait     │  │ 控制     │  │  Safety FSM        │   │
│   └──────────┘  └──────────┘  └────────────────────┘   │
└────────────────────┬────────────────────────────────────┘
                     │ CAN Bus (1Mbps)
     ┌───────────────┼───────────────┬───────────────────┐
     ▼               ▼               ▼                   ▼
┌─────────┐   ┌─────────┐   ┌─────────┐         ┌─────────┐
│ 髋关节   │   │ 膝关节   │   │ 踝关节   │   ...   │ 脊柱模块 │
│ Hip Node│   │Knee Node│   │Ankle Node│         │Spine Node│
│         │   │         │   │         │         │         │
│ ┌─────┐ │   │ ┌─────┐ │   │ ┌─────┐ │         │ ┌─────┐ │
│ │IMU  │ │   │ │IMU  │ │   │ │IMU  │ │         │ │IMU  │ │
│ │编码器│ │   │ │编码器│ │   │ │编码器│ │         │ │编码器│ │
│ │电机  │ │   │ │电机  │ │   │ │电机  │ │         │ │电机  │ │
│ └─────┘ │   │ └─────┘ │   │ └─────┘ │         │ └─────┘ │
└─────────┘   └─────────┘   └─────────┘         └─────────┘
```

## 核心模块

| 模块 | 功能 | 文件 |
|------|------|------|
| **传感器** | IMU姿态解算、编码器角度采集、力传感器读取 | `firmware/src/sensors/` |
| **电机驱动** | FOC矢量控制、PID力矩/位置/速度环 | `firmware/src/motors/` |
| **控制算法** | 步态相位检测、导纳控制、力位混合控制 | `firmware/src/control/` |
| **通信协议** | CAN总线多节点同步、串口调试协议 | `firmware/src/comm/` |
| **仿真平台** | Python运动学仿真、控制算法验证 | `simulation/` |

## 硬件拓扑

```
每个关节节点包含:
  - MCU:         STM32G431 (Cortex-M4, 170MHz)
  - IMU:         ICM-20948 (9轴, SPI)
  - 编码器:       AS5047P (14-bit 磁编码器, SPI)
  - 电机驱动:     DRV8301 + 6×MOSFET (三相桥)
  - 电机:        BLDC 外转子无刷电机 (KV90~150)
  - 减速器:       谐波/行星减速器 (1:50~1:100)
  - 力传感器:     应变片 + HX711 (可选)
  - 通信:         CAN FD (TJA1050)
```

## 快速开始

### 固件编译

```bash
# 安装 PlatformIO
pip install platformio

# 编译主控节点
cd firmware
pio run -e master

# 编译关节节点
pio run -e joint

# 烧录
pio run -e joint --target upload
```

### 仿真运行

```bash
cd simulation
pip install numpy matplotlib
python simple_exo_sim.py
```

## 控制策略

1. **步态相位检测** — 基于IMU和编码器的有限状态机，识别站立/摆动相
2. **导纳控制** — 虚拟弹簧-阻尼模型，让人"感受"到恰当的辅助力
3. **力矩前馈** — 根据当前步态相位查表输出预设辅助力矩
4. **安全保护** — 力矩限幅、速度限幅、急停、掉电抱闸

## 应用场景

- **负重行军**: 下肢外骨骼，减轻30~50%负重感
- **工业辅助**: 腰部/上肢外骨骼，减少重复劳动损伤
- **康复训练**: 步态康复，偏瘫/截瘫辅助行走
- **残疾人辅助**: 截肢/肌无力患者的日常运动补偿

## 开源协议

Apache 2.0 — 欢迎贡献，商用友好。

## 目录结构

```
exoskeleton-os/
├── README.md
├── LICENSE
├── docs/
│   └── technical_plan.md        # 详细技术方案
├── firmware/
│   ├── platformio.ini
│   ├── src/
│   │   ├── main.cpp              # 主入口
│   │   ├── config.h              # 全局配置
│   │   ├── sensors/
│   │   │   ├── imu.h / imu.cpp
│   │   │   ├── encoder.h / encoder.cpp
│   │   │   └── sensor_fusion.h / sensor_fusion.cpp
│   │   ├── motors/
│   │   │   ├── motor_driver.h / motor_driver.cpp
│   │   │   ├── pid_controller.h / pid_controller.cpp
│   │   │   └── foc_control.h / foc_control.cpp
│   │   ├── control/
│   │   │   ├── gait_detector.h / gait_detector.cpp
│   │   │   ├── admittance_control.h / admittance_control.cpp
│   │   │   └── state_machine.h / state_machine.cpp
│   │   └── comm/
│   │       ├── can_protocol.h / can_protocol.cpp
│   │       └── uart_protocol.h / uart_protocol.cpp
├── simulation/
│   ├── simple_exo_sim.py         # 简易仿真
│   └── requirements.txt
└── hardware/
    └── BOM.md                    # 物料清单
```
