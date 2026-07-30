# Exoskeleton-OS 详细技术方案

## 1. 系统概述

Exoskeleton-OS 是一套**模块化、可配置**的动力外骨骼软硬件开源方案。核心理念：

> 传感器捕捉人体运动意图 → 主控实时解算 → 电机精准输出辅助力矩

支持从**单关节辅助**（如膝关节康复）到**全身外骨骼**（如负重行军）的全场景部署。

### 架构设计原则

- **节点即模块**：每个关节（髋/膝/踝/肩/肘/腕/脊柱）是一个独立CAN节点，可独立工作或任意组合
- **集中算力，分布执行**：一台主控MCU负责全系统协调，各关节节点负责本地的伺服闭环
- **边缘自主，云端可选**：上位机（SoM）在本地处理AI/通信/显示，不依赖网络
- **安全优先**：三级保护（软件限幅 → 硬件过流 → 机械抱闸），任何一级触发立即停止

---

## 2. 系统拓扑

```
                        ┌─────────────────────┐
                        │    AR 眼镜 (HUD)     │
                        │  XREAL / Vuzix / DIY│
                        └──────────┬──────────┘
                                   │ MIPI DSI / HDMI
┌──────────────────────────────────┼──────────────────────────────────────────┐
│                         上位机 SoM (Linux)                                   │
│                     Allwinner T527 / Rockchip RK3568                         │
│  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────────────────┐ │
│  │ WiFi AP  │ │ Camera   │ │ OTA 升级  │ │ REST API │ │ WebRTC 远程监控  │ │
│  │ (手机连接)│ │ (VR视角) │ │ 管理      │ │ (端口)   │ │ (远程VR/Web)    │ │
│  └──────────┘ └──────────┘ └──────────┘ └──────────┘ └──────────────────┘ │
│                    SPI (10MHz)                                               │
└──────────────────────┬───────────────────────────────────────────────────────┘
                       │
┌──────────────────────▼───────────────────────────────────────────────────────┐
│                     主控 MCU: STM32H743 (480MHz)                             │
│  ┌──────────┐ ┌──────────────┐ ┌──────────┐ ┌──────────┐ ┌────────────┐   │
│  │ State    │ │ Gait Phase   │ │ Admittance│ │ Torque   │ │ Safety     │   │
│  │ Machine  │ │ Detection    │ │ Control   │ │ Feed-    │ │ Monitor    │   │
│  │ (FSM)    │ │ (FSM + ML)   │ │ (虚拟导纳) │ │ forward  │ │ (Watchdog) │   │
│  └──────────┘ └──────────────┘ └──────────┘ └──────────┘ └────────────┘   │
│                         CAN FD Bus (5Mbps)                                   │
└──────────────────────┬───────────────────────────────────────────────────────┘
                       │
       ┌───────────────┼───────────────┬───────────────┬───────────────────┐
       ▼               ▼               ▼               ▼                   ▼
┌────────────┐ ┌────────────┐ ┌────────────┐ ┌────────────┐      ┌────────────┐
│ HIP_RIGHT  │ │ HIP_LEFT   │ │ KNEE_RIGHT │ │ KNEE_LEFT  │ ...  │ SPINE_NODE │
│ STM32G431  │ │ STM32G431  │ │ STM32G431  │ │ STM32G431  │      │ STM32G431  │
│            │ │            │ │            │ │            │      │            │
│ ┌────────┐ │ │ ┌────────┐ │ │ ┌────────┐ │ │ ┌────────┐ │      │ ┌────────┐ │
│ │IMU     │ │ │ │IMU     │ │ │ │IMU     │ │ │ │IMU     │ │      │ │IMU     │ │
│ │Encoder │ │ │ │Encoder │ │ │ │Encoder │ │ │ │Encoder │ │      │ │Encoder │ │
│ │Motor   │ │ │ │Motor   │ │ │ │Motor   │ │ │ │Motor   │ │      │ │Motor   │ │
│ │Driver  │ │ │ │Driver  │ │ │ │Driver  │ │ │ │Driver  │ │      │ │Driver  │ │
│ └────────┘ │ │ └────────┘ │ │ └────────┘ │ │ └────────┘ │      │ └────────┘ │
└────────────┘ └────────────┘ └────────────┘ └────────────┘      └────────────┘
                           48V Power Bus (BMS + Battery Pack)
```

---

## 3. 硬件选型与方案

### 3.1 关节节点 (Joint Node)

每个关节节点是一个独立的伺服驱动单元：

| 组件 | 型号 | 核心参数 | 作用 |
|------|------|----------|------|
| MCU | STM32G431CBU6 | Cortex-M4, 170MHz, FPU, 2×ADC, CAN-FD | 本关节伺服控制 |
| IMU | ICM-20948 (TDK) | 9轴 (Gyro+Accel+Mag), SPI, 1kHz | 关节姿态检测 |
| 编码器 | AS5047P (ams) | 14-bit, SPI, 28000rpm | 电机转子角度 |
| 电机驱动 | DRV8301 + 6×CSD19536 | 3相栅极驱动, 60V/55A | PWM→三相电流 |
| 电机 | 5010外转子BLDC | KV90, 24N28P, 转矩~2.5Nm | 关节驱动器 |
| 减速器 | 谐波减速器 CSF-14 | 1:50, 峰值转矩 54Nm | 增矩减速 |
| 电流采样 | INA240A1 | 双向, 20V/V, PWM抑制 | 相电流FOC |
| 通信 | TJA1051T/3 | CAN FD, 5Mbps | 总线通信 |
| 温度 | NTC热敏电阻 | 10kΩ @25°C | 电机/驱动温度保护 |

### 3.2 主控节点 (Master Node)

| 组件 | 型号 | 核心参数 |
|------|------|----------|
| MCU | STM32H743VIT6 | Cortex-M7, 480MHz, 2MB Flash, 1MB RAM |
| IMU | ICM-20948 | 用于全身姿态参考（躯干） |
| CAN | 3× TJA1051T/3 | 3路CAN FD同时监听（可扩展） |
| 存储 | W25Q128 (16MB SPI Flash) | 参数/日志存储 |
| 看门狗 | 外部WDT (TPS3823) | 独立硬件看门狗 |

### 3.3 上位机 SoM (Edge Compute) —— 穿在身上的"大脑"

SoM 运行 Linux，负责所有"不硬实时"的任务：

| 组件 | 型号 | 核心参数 | 作用 |
|------|------|----------|------|
| SoM 核心板 | **Allwinner T527** 或 **RK3568** | 4~8×A55, 2~4GB RAM, 16~32GB eMMC | 主处理器 |
| WiFi/BT | AW-CM358 (on-board) | WiFi 6 + BT 5.2 | 手机连接/BLE外设 |
| 摄像头 | IMX415 MIPI CSI | 4K, 120°广角 | 第一人称VR视角 |
| 显示器接口 | MIPI DSI 4-lane | 1080p输出 | AR眼镜/抬头显示 |
| 存储 | TF卡槽 + eMMC | 128GB+ | 记录运动数据/日志 |
| 音频 | ES8388 编解码 | 麦克风+扬声器 | 语音控制/报警 |
| GPS/北斗 | ATGM336H | 定位±2.5m | 室外场景定位 |
| 通信接口 | SPI, UART, I2C, USB OTG | — | 与主控MCU通信 |

**SoM 运行的功能**：

```
┌──────────────────────────────────────────┐
│              Edge Compute Services        │
├──────────────────────────────────────────┤
│ 1. WiFi AP (hostapd)    手机直连热点     │
│ 2. Web Server (Nginx)   管理界面 + API    │
│ 3. Camera Pipeline      视频采集 + 推流    │
│ 4. OTA Manager          固件升级管理      │
│ 5. Data Logger          IMU/关节数据存储   │
│ 6. WebRTC Signaling     远程VR/Web监控    │
│ 7. Voice Assistant      Vosk/Whisper     │
│ 8. AR Overlay Render    叠加状态信息      │
└──────────────────────────────────────────┘
```

### 3.4 电源系统

| 组件 | 型号 | 参数 | 说明 |
|------|------|------|------|
| 电芯 | Samsung 50E 21700 | 3.6V/5000mAh, 13S8P配置 | 104颗电芯 |
| 电池包 | 13S8P | **46.8V/40Ah ≈ 1.87kWh** | 背包式安装 |
| BMS | JBD-SP25S003 | 13S, 100A, RS485+CAN | 均衡+保护 |
| DC-DC 48→12V | LTC7801 | 100W | 给SoM/散热风扇供电 |
| DC-DC 48→5V | TPS54560 | 25W | 给MCU/传感器供电 |
| DC-DC 5→3.3V | AMS1117 | 3W | 给数字逻辑供电 |

**续航估算（8小时+，下肢外骨骼负重场景）**：

| 关节 | 额定功率 | 平均功率 | ×8h能耗 |
|------|----------|----------|---------|
| 髋关节×2 | 2×200W | 2×60W | 960Wh |
| 膝关节×2 | 2×120W | 2×40W | 640Wh |
| 踝关节×2 | 2×80W | 2×25W | 400Wh |
| SoM + MCU + 传感器 | 15W | 15W | 120Wh |
| **总计** | — | **~265W** | **~2.12kWh** |

1.87kWh 的电池包在平均265W负载下可运行约 **7小时**。
高负载场景（全速奔跑/爬山）续航约 **3-4小时**。
可通过增加并联电芯提升续航（13S12P → ~11小时）。

### 3.5 VR/AR 接口预留

| 功能 | 硬件接口 | 协议/技术 | 说明 |
|------|----------|-----------|------|
| **穿戴者AR HUD** | MIPI DSI / HDMI 输出 | 自定义叠加层(DRM/KMS) | AR眼镜显示电量/步态/倾斜角 |
| **远程VR监控** | WiFi → 互联网 → 远程VR头显 | WebRTC + WebXR | 远程操作员通过VR看到现场 |
| **3D视角摄像头** | 2× MIPI CSI-2 摄像头 | 双目立体 | 位于胸部/头盔，采集第一人称视角 |
| **Web管理后台** | WiFi AP → 手机浏览器 | React/WebGL 3D | 手机/电脑实时查看3D外骨骼模型 |
| **语音控制** | I2S麦克风阵列 | Vosk离线语音识别 | "切换模式"/"增加助力" |

---

## 4. 控制算法详解

### 4.1 步态相位检测

```
       ┌──────────────────────────────────────────┐
       │              Gait Cycle (步态周期)         │
       ├────────────┬───────────┬─────────────────┤
       │  Stance    │  Pre-Swing│  Swing          │
       │  (支撑相)   │  (预摆动)  │  (摆动相)        │
       │  60%周期    │  10%周期   │  30%周期         │
       └────────────┴───────────┴─────────────────┘
                         ↑
                    Heel Strike (脚跟触地) → 下一个周期的开始

检测依据:
  - 足底压力传感器（FSR）: 判断脚是否着地
  - 膝关节 IMU 角度: 屈曲→伸展→屈曲的周期性模式
  - 髋关节编码器角度: 前摆→后蹬的周期性模式
  - 踝关节角度: 背屈→跖屈变化

FSM 状态切换:
  [Standing] ──(压力>阈值 && 髋角>0)──→ [Stance]
  [Stance]   ──(膝关节角速度<0)──────→ [Heel Off]
  [Heel Off] ──(足底压力=0)──────────→ [Swing]
  [Swing]    ──(足底压力>阈值)────────→ [Heel Strike] → [Stance]
  [Any]      ──(急停按钮/过流)────────→ [Emergency Stop]
```

### 4.2 导纳控制

```
目标: 让人感觉外骨骼是"自己身体的一部分"，而不是一个在推拉自己的机器人。

物理模型:
    F_ext = M·ẍ + B·ẋ + K·x

其中:
    F_ext = 人施加的交互力（传感器测量）
    M = 虚拟惯量（设得小 → 感觉轻巧）
    B = 虚拟阻尼（设得大 → 感觉稳定）
    K = 虚拟刚度（设得大 → 跟随紧）
    x, ẋ, ẍ = 位置、速度、加速度（期望轨迹修正）

实际实现:
    Δθ_desired = ∫∫ (F_ext - B·Δθ̇ - K·Δθ) / M  dt²
    → 将交互力映射为关节角度的微调量
    → 叠加到前馈力矩上
```

### 4.3 力位混合控制架构

```
                        ┌──────────────┐
        步态相位  ─────→│  Torque LUT  │──→ τ_ff (前馈力矩)
                        └──────────────┘
                                                  ┌──────────┐
        交互力 F_ext ──→│Admittance Filter│──→ Δθ_ref ──→│+│──→ PID ──→ 电机
                                                  │          │
        编码器 θ_actual ──────────────────────────→│(-)       │
                                                  └──────────┘
        电流传感器 ──────────────────────────────────→ 电流环 (内环FOC)
```

组成为：
- **前馈层**：步态查表 → 预设力矩 τ_ff（快速响应）
- **导纳层**：交互力 → 轨迹修正 Δθ_ref（柔顺性）
- **位置环**：PID 跟踪 (θ_ff + Δθ_ref)（准确性）
- **电流环**：FOC dq轴电流控制（最内层，10kHz）

### 4.4 安全状态机

```
                    ┌──────────┐
          上电 ────→│   INIT   │
                    └────┬─────┘
                         │ 自检通过
                    ┌────▼─────┐
                    │  IDLE    │←──────────────┐
                    └────┬─────┘               │
                         │ 启动指令             │
                    ┌────▼─────┐               │
                    │  ACTIVE  │──→ 故障 ──────┘
                    └────┬─────┘
                         │ 急停/故障
                    ┌────▼─────┐
                    │  FAULT   │ (需手动复位)
                    └──────────┘

故障触发条件:
  - 电流 > 额定值 × 2.5 (过流)
  - 关节角度 > 限幅 (超行程)
  - 电机速度 > 额定值 × 1.5 (超速)
  - 温度 > 80°C (过热)
  - CAN通信超时 > 50ms
  - 看门狗超时
  - IMU 数据异常
```

---

## 5. 通信协议

### 5.1 CAN FD 帧格式

```
ID 结构 (29-bit Extended ID):
┌──────┬──────┬──────┬────────┬──────────────┐
│ Prio │ Type │ Src  │  Dst   │   Msg ID     │
│ 3bit │ 3bit │ 5bit │  5bit  │   13bit      │
└──────┴──────┴──────┴────────┴──────────────┘

消息类型:
  0x0: 紧急/故障
  0x1: 控制指令 (力矩/位置/速度)
  0x2: 传感器数据 (角度/角速度/电流)
  0x3: 配置参数 (PID参数/限幅)
  0x4: OTA固件块
  0x5: 心跳/状态
  0x6: 同步帧 (时间戳)
  0x7: 调试/日志

优先级:
  0: 紧急停机 (最高)
  1: 控制指令
  2: 状态反馈
  3: 同步
  4-7: 普通

节点地址:
  0x00: 主控
  0x01-0x02: 髋 (R/L)
  0x03-0x04: 膝 (R/L)
  0x05-0x06: 踝 (R/L)
  0x07-0x08: 肩 (R/L)
  0x09-0x0A: 肘 (R/L)
  0x0B-0x0C: 腕 (R/L)
  0x0D: 脊柱
  0x0E: 颈
  0x0F: 广播
  0x10-0x1F: 预留扩展
```

### 5.2 上位机 REST API

SoM 通过 SPI 读取主控MCU的数据，暴露为 REST API：

```
GET  /api/v1/status           # 全系统状态 (电量/模式/温度/故障)
GET  /api/v1/joints           # 所有关节实时数据 (角度/力矩/温度)
GET  /api/v1/joints/{id}      # 单个关节数据
GET  /api/v1/imu              # 全身IMU数据
POST /api/v1/mode             # 切换模式 (standby/walk/run/stair/...)
POST /api/v1/assist           # 设置助力级别 (0-100%)
POST /api/v1/params           # 远程设置PID/导纳参数
GET  /api/v1/logs             # 下载运动日志
POST /api/v1/ota/upload       # 上传固件
POST /api/v1/ota/flash        # 触发OTA升级
GET  /api/v1/camera/stream    # 获取相机推流地址
GET  /api/v1/webrtc/sdp       # WebRTC SDP协商
WS   /api/v1/ws               # WebSocket 实时推流 (100Hz)
```

### 5.3 OTA 升级流程

```
手机/PC ──(HTTP POST)──→ SoM (/api/v1/ota/upload)
  │
  ▼
SoM 将固件 .bin 存入本地
  │
  ▼
SoM ──(SPI)──→ 主控MCU: "准备OTA，目标节点: KNEE_RIGHT"
  │
  ▼
主控MCU ──(CAN)──→ 目标节点: "进入BOOTLOADER模式"
  │
  ▼
SoM ──(SPI→CAN)──→ 目标节点: {分块发送固件 + CRC校验}
  │
  ▼
目标节点: 写入Flash → 校验 → "SUCCESS"
  │
  ▼
主控MCU ──(CAN)──→ 目标节点: "重启→新固件"
  │
  ▼
系统恢复正常运行，上报新版本号
```

---

## 6. 软件架构

### 6.1 固件代码结构 (STM32)

```
firmware/
├── src/
│   ├── main.cpp                    # 主函数 + FreeRTOS任务
│   ├── config.h                    # 全局配置
│   ├── sensors/
│   │   ├── imu.h / imu.cpp         # ICM-20948 驱动
│   │   ├── encoder.h / encoder.cpp # AS5047P 驱动
│   │   └── sensor_fusion.h/.cpp    # Madgwick AHRS姿态融合
│   ├── motors/
│   │   ├── motor_driver.h/.cpp     # BLDC驱动抽象层
│   │   ├── pid_controller.h/.cpp   # PID (位置/速度/力矩)
│   │   └── foc_control.h/.cpp      # FOC算法 (Clark/Park/SVPWM)
│   ├── control/
│   │   ├── gait_detector.h/.cpp    # 步态FSM
│   │   ├── admittance_control.h/.cpp # 导纳控制
│   │   └── state_machine.h/.cpp    # 系统级安全FSM
│   ├── comm/
│   │   ├── can_protocol.h/.cpp     # CAN FD协议栈
│   │   └── uart_protocol.h/.cpp    # 串口调试协议
│   └── edge_bridge.h/.cpp          # 与SoM的SPI通信桥
├── platformio.ini                  # PlatformIO配置
└── CMakeLists.txt                  # 备选CMake构建
```

### 6.2 SoM 软件结构 (Linux)

```
som/
├── src/
│   ├── api_server.py               # FastAPI/Flask REST API服务
│   ├── ota_manager.py              # OTA固件管理
│   ├── camera_stream.py            # GStreamer/FFmpeg 视频推流
│   ├── webrtc_signaling.py         # WebRTC信令服务
│   ├── ar_overlay.py               # AR眼镜叠加层渲染
│   ├── spi_bridge.py               # SPI通信（与主控MCU）
│   ├── data_logger.py              # 数据记录
│   └── voice_control.py            # 语音命令
├── requirements.txt
├── systemd/
│   ├── exo-api.service
│   ├── exo-camera.service
│   └── exo-ota.service
└── Dockerfile                      # 容器化部署
```

---

## 7. 开发路线图

| 阶段 | 内容 | 时间 |
|------|------|------|
| **Phase 1** | 单关节原型：膝关节节点 + 主控MCU + 基本FOC控制 | 2-3月 |
| **Phase 2** | 下肢双关节：髋+膝联动 + 步态检测 + 导纳控制 | 3-4月 |
| **Phase 3** | 全下肢：髋+膝+踝 + 负重测试 + 安全认证 | 2-3月 |
| **Phase 4** | 上肢模块：肩+肘 + 腰部支撑 + 上肢/下肢协同 | 3-4月 |
| **Phase 5** | SoM集成：上位机 + API + OTA + AR/VR链路 | 2-3月 |
| **Phase 6** | 产品化：工业设计 + 可靠性测试 + 认证 | 4-6月 |

---

## 8. 关键性能指标

| 指标 | 目标值 |
|------|--------|
| 控制回路频率 | 10kHz (电流环), 1kHz (位置/力环) |
| CAN通信延迟 | <200μs |
| 关节力矩密度 | >3Nm/kg |
| 系统总重量 | <25kg (全身, 不含电池) |
| 电池包重量 | <12kg (13S8P, 1.87kWh) |
| 负重辅助效率 | >50% (即30kg负重感≈15kg) |
| 步态误判率 | <5% |
| 故障响应时间 | <10ms |
| OTA升级时间 | <60s (单节点固件 ~256KB) |
| 防护等级 | IP54 (防溅水+防尘) 目标 IP65 |

---

## 9. 开源信息

- **协议**: Apache 2.0
- **硬件**: 提供完整的原理图 (KiCad) + PCB Gerber + 3D打印件 (STEP/STL)
- **固件**: C++ (STM32 HAL + FreeRTOS)，跨平台可移植
- **上位机**: Python/C，支持 Docker 容器化
- **仿真**: Python + NumPy，验证控制算法

## 10. 目录完整结构

```
exoskeleton-os/
├── README.md                      # 项目概述
├── LICENSE                        # Apache 2.0
├── docs/
│   ├── technical_plan.md          # 本文档
│   ├── architecture.md            # 软件架构详解
│   └── api_reference.md           # API文档
├── firmware/
│   ├── platformio.ini
│   ├── CMakeLists.txt
│   └── src/
│       ├── main.cpp
│       ├── config.h
│       ├── edge_bridge.h/.cpp
│       ├── sensors/
│       ├── motors/
│       ├── control/
│       └── comm/
├── som/
│   ├── requirements.txt
│   ├── src/
│   └── systemd/
├── simulation/
│   ├── simple_exo_sim.py
│   └── requirements.txt
└── hardware/
    ├── BOM.md
    ├── schematics/                # KiCad原理图
    ├── pcb/                       # PCB layout
    └── mechanical/                # 3D models (STEP/STL)
```
