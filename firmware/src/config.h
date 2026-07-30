/**
 * Exoskeleton-OS  全局配置文件
 *
 * 本文件定义了整个外骨骼系统的运行参数。
 * 根据你的外骨骼构型修改此文件即可适配不同关节/场景。
 */

#ifndef EXO_CONFIG_H
#define EXO_CONFIG_H

#include <stdint.h>

// ============================================================================
// 1. 节点身份 —— 编译时通过 -DNODE_ID=0x01 指定
// ============================================================================
#ifndef NODE_ID
#define NODE_ID  0x00          // 0x00=主控, 0x01=右髋, 0x03=右膝, 等等
#endif

#define NODE_IS_MASTER  (NODE_ID == 0x00)

// ============================================================================
// 2. 控制环路频率
// ============================================================================
#define CURRENT_LOOP_HZ      10000   // 电流环: 10kHz
#define POSITION_LOOP_HZ      1000   // 位置/力环: 1kHz
#define STATE_MACHINE_HZ       100   // 状态机/步态检测: 100Hz
#define CAN_HEARTBEAT_HZ        10   // 心跳帧: 10Hz
#define IMU_SAMPLE_HZ         1000   // IMU采样: 1kHz

// ============================================================================
// 3. 关节物理参数 (每个关节独立配置)
// ============================================================================
#if NODE_ID == 0x01 || NODE_ID == 0x02   // 髋关节
  #define JOINT_NAME             "HIP"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          80.0f
  #define MAX_VELOCITY_RADS      8.0f
  #define MAX_ANGLE_RAD          (3.14159f * 0.7f)   // ±126°
  #define MIN_ANGLE_RAD          (-3.14159f * 0.5f)  // -90°
  #define MOTOR_KV               90.0f
  #define MOTOR_PHASE_RESISTANCE 0.15f
  #define MOTOR_PHASE_INDUCTANCE 0.00015f
  #define CURRENT_LIMIT_A        25.0f
  #define RATED_CURRENT_A        12.0f
  #define PID_POS_P              50.0f
  #define PID_POS_I              2.0f
  #define PID_POS_D              0.5f
  #define PID_VEL_P              0.8f
  #define PID_VEL_I              0.02f
  #define PID_VEL_D              0.001f
  #define PID_CUR_P              2.0f
  #define PID_CUR_I              0.05f

#elif NODE_ID == 0x03 || NODE_ID == 0x04 // 膝关节
  #define JOINT_NAME             "KNEE"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          50.0f
  #define MAX_VELOCITY_RADS      10.0f
  #define MAX_ANGLE_RAD          0.0f           // 完全伸展
  #define MIN_ANGLE_RAD          (-2.356f)      // -135° 屈膝
  #define MOTOR_KV               120.0f
  #define MOTOR_PHASE_RESISTANCE 0.12f
  #define MOTOR_PHASE_INDUCTANCE 0.00010f
  #define CURRENT_LIMIT_A        20.0f
  #define RATED_CURRENT_A        10.0f
  #define PID_POS_P              60.0f
  #define PID_POS_I              3.0f
  #define PID_POS_D              0.8f
  #define PID_VEL_P              1.0f
  #define PID_VEL_I              0.03f
  #define PID_VEL_D              0.002f
  #define PID_CUR_P              2.5f
  #define PID_CUR_I              0.06f

#elif NODE_ID == 0x05 || NODE_ID == 0x06 // 踝关节
  #define JOINT_NAME             "ANKLE"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          30.0f
  #define MAX_VELOCITY_RADS      12.0f
  #define MAX_ANGLE_RAD          0.52f         // +30° 背屈
  #define MIN_ANGLE_RAD          (-0.87f)      // -50° 跖屈
  #define MOTOR_KV               150.0f
  #define MOTOR_PHASE_RESISTANCE 0.10f
  #define MOTOR_PHASE_INDUCTANCE 0.00008f
  #define CURRENT_LIMIT_A        15.0f
  #define RATED_CURRENT_A        7.0f
  #define PID_POS_P              40.0f
  #define PID_POS_I              1.5f
  #define PID_POS_D              0.3f
  #define PID_VEL_P              0.6f
  #define PID_VEL_I              0.015f
  #define PID_VEL_D              0.001f
  #define PID_CUR_P              2.0f
  #define PID_CUR_I              0.04f

#elif NODE_ID == 0x07 || NODE_ID == 0x08 // 肩关节
  #define JOINT_NAME             "SHOULDER"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          40.0f
  #define MAX_VELOCITY_RADS      6.0f
  #define MAX_ANGLE_RAD          3.14f
  #define MIN_ANGLE_RAD          (-0.8f)
  #define MOTOR_KV               100.0f
  #define MOTOR_PHASE_RESISTANCE 0.13f
  #define MOTOR_PHASE_INDUCTANCE 0.00012f
  #define CURRENT_LIMIT_A        18.0f
  #define RATED_CURRENT_A        9.0f
  #define PID_POS_P              45.0f
  #define PID_POS_I              2.0f
  #define PID_POS_D              0.5f
  #define PID_VEL_P              0.7f
  #define PID_VEL_I              0.02f
  #define PID_VEL_D              0.001f
  #define PID_CUR_P              2.0f
  #define PID_CUR_I              0.05f

#elif NODE_ID == 0x0D                  // 脊柱
  #define JOINT_NAME             "SPINE"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          60.0f
  #define MAX_VELOCITY_RADS      3.0f
  #define MAX_ANGLE_RAD          0.35f
  #define MIN_ANGLE_RAD          (-0.35f)
  #define MOTOR_KV               90.0f
  #define MOTOR_PHASE_RESISTANCE 0.15f
  #define MOTOR_PHASE_INDUCTANCE 0.00015f
  #define CURRENT_LIMIT_A        20.0f
  #define RATED_CURRENT_A        10.0f
  #define PID_POS_P              80.0f
  #define PID_POS_I              5.0f
  #define PID_POS_D              1.0f
  #define PID_VEL_P              2.0f
  #define PID_VEL_I              0.05f
  #define PID_VEL_D              0.005f
  #define PID_CUR_P              3.0f
  #define PID_CUR_I              0.08f

#elif NODE_ID == 0x00                  // 主控 (无电机, 使用默认值)
  #define JOINT_NAME             "MASTER"
  #define MOTOR_POLE_PAIRS       0
  #define GEAR_RATIO             1.0f
  #define MAX_TORQUE_NM          0.0f
  #define MAX_VELOCITY_RADS      0.0f
  #define MAX_ANGLE_RAD          0.0f
  #define MIN_ANGLE_RAD          0.0f
  #define MOTOR_KV               0.0f
  #define MOTOR_PHASE_RESISTANCE 0.0f
  #define MOTOR_PHASE_INDUCTANCE 0.0f
  #define CURRENT_LIMIT_A        0.0f
  #define RATED_CURRENT_A        0.0f
  #define PID_POS_P              0.0f
  #define PID_POS_I              0.0f
  #define PID_POS_D              0.0f
  #define PID_VEL_P              0.0f
  #define PID_VEL_I              0.0f
  #define PID_VEL_D              0.0f
  #define PID_CUR_P              0.0f
  #define PID_CUR_I              0.0f

#else   // 默认 / 扩展关节
  #define JOINT_NAME             "GENERIC"
  #define MOTOR_POLE_PAIRS       14
  #define GEAR_RATIO             50.0f
  #define MAX_TORQUE_NM          30.0f
  #define MAX_VELOCITY_RADS      8.0f
  #define MAX_ANGLE_RAD          1.57f
  #define MIN_ANGLE_RAD          (-1.57f)
  #define MOTOR_KV               120.0f
  #define MOTOR_PHASE_RESISTANCE 0.12f
  #define MOTOR_PHASE_INDUCTANCE 0.00010f
  #define CURRENT_LIMIT_A        15.0f
  #define RATED_CURRENT_A        8.0f
  #define PID_POS_P              50.0f
  #define PID_POS_I              2.0f
  #define PID_POS_D              0.5f
  #define PID_VEL_P              0.8f
  #define PID_VEL_I              0.02f
  #define PID_VEL_D              0.001f
  #define PID_CUR_P              2.0f
  #define PID_CUR_I              0.05f
#endif

// ============================================================================
// 4. 导纳控制参数
// ============================================================================
#define ADMITTANCE_MASS_KG       2.0f    // 虚拟惯量
#define ADMITTANCE_DAMPING       15.0f   // 虚拟阻尼 (Ns/m)
#define ADMITTANCE_STIFFNESS     80.0f   // 虚拟刚度 (N/m)
#define ADMITTANCE_MAX_DELTA_RAD 0.3f    // 最大位置修正 (rad)

// ============================================================================
// 5. 步态检测参数
// ============================================================================
#define GAIT_STANCE_THRESHOLD_ANG_VEL  0.5f     // rad/s, 低于此值为站立
#define GAIT_SWING_MIN_ANG_VEL         2.0f     // rad/s, 高于此值判定摆动
#define GAIT_FSR_THRESHOLD             100.0f   // 足底压力阈值 (ADC值)
#define GAIT_MIN_CYCLE_TIME_MS         400      // 最短步态周期
#define GAIT_SMOOTH_WINDOW             5        // 滑动平均窗口

// ============================================================================
// 6. 安全保护参数
// ============================================================================
#define SAFETY_OVERCURRENT_FACTOR  2.5f    // 过流 = 额定电流 × 此值
#define SAFETY_OVERTEMP_C          80.0f   // 过热温度
#define SAFETY_WARNING_TEMP_C      65.0f   // 预警温度
#define SAFETY_CAN_TIMEOUT_MS      50      // CAN通信超时
#define SAFETY_WATCHDOG_TIMEOUT_MS 100     // 看门狗超时
#define SAFETY_MAX_POS_ERROR_RAD   0.3f    // 最大跟随误差

// ============================================================================
// 7. CAN 总线参数
// ============================================================================
#define CAN_BAUDRATE            5000000   // CAN FD: 5Mbps
#define CAN_DATA_BAUDRATE       5000000   // 数据段速率
#define CAN_FRAME_PERIOD_US     1000      // 关键帧发送间隔 1ms
#define CAN_PACKET_MAX_DATA     64        // CAN FD 最大数据长度

// CAN 消息类型
#define CAN_TYPE_EMERGENCY      0x0
#define CAN_TYPE_COMMAND        0x1
#define CAN_TYPE_FEEDBACK       0x2
#define CAN_TYPE_CONFIG         0x3
#define CAN_TYPE_OTA            0x4
#define CAN_TYPE_HEARTBEAT      0x5
#define CAN_TYPE_SYNC           0x6
#define CAN_TYPE_DEBUG          0x7

// ============================================================================
// 8. SPI 通信参数 (主控↔上位机)
// ============================================================================
#define EDGE_SPI_BAUDRATE       10000000  // 10MHz
#define EDGE_SPI_PACKET_SIZE    256       // 每帧最大字节数
#define EDGE_SPI_SYNC_PERIOD_MS 10        // 同步周期

// ============================================================================
// 9. 引脚定义 (按 STM32G431 标准)
// ============================================================================
// -- SPI1: 电机编码器 (AS5047P)
#define PIN_ENC_SPI              (&hspi1)
#define PIN_ENC_CS               GPIOB, GPIO_PIN_0
#define PIN_ENC_SCK              GPIOA, GPIO_PIN_5
#define PIN_ENC_MISO             GPIOA, GPIO_PIN_6
#define PIN_ENC_MOSI             GPIOA, GPIO_PIN_7

// -- SPI2: IMU (ICM-20948)
#define PIN_IMU_SPI              (&hspi2)
#define PIN_IMU_CS               GPIOB, GPIO_PIN_12
#define PIN_IMU_SCK              GPIOB, GPIO_PIN_13
#define PIN_IMU_MISO             GPIOB, GPIO_PIN_14
#define PIN_IMU_MOSI             GPIOB, GPIO_PIN_15

// -- PWM: 三相桥 (TIM1 CH1/2/3)
#define PIN_PWM_UH               GPIOA, GPIO_PIN_8   // TIM1_CH1
#define PIN_PWM_UL               GPIOB, GPIO_PIN_13  // TIM1_CH1N
#define PIN_PWM_VH               GPIOA, GPIO_PIN_9   // TIM1_CH2
#define PIN_PWM_VL               GPIOB, GPIO_PIN_14  // TIM1_CH2N
#define PIN_PWM_WH               GPIOA, GPIO_PIN_10  // TIM1_CH3
#define PIN_PWM_WL               GPIOB, GPIO_PIN_15  // TIM1_CH3N
#define PIN_EN_GATE              GPIOA, GPIO_PIN_4   // DRV8301 ENABLE

// -- ADC: 相电流 (ADC1/2, 注入通道)
#define PIN_CURRENT_U            GPIOA, GPIO_PIN_0   // ADC1_IN1 (INA240)
#define PIN_CURRENT_V            GPIOA, GPIO_PIN_1   // ADC1_IN2
#define PIN_CURRENT_W            GPIOA, GPIO_PIN_2   // ADC1_IN3
#define PIN_VBUS_SENSE           GPIOA, GPIO_PIN_3   // ADC1_IN4 (母线电压)
#define PIN_TEMP_MOTOR           GPIOA, GPIO_PIN_6   // ADC2_IN3 (电机温度)
#define PIN_TEMP_DRIVER          GPIOA, GPIO_PIN_7   // ADC2_IN4 (驱动温度)

// -- CAN
#define PIN_CAN_TX               GPIOA, GPIO_PIN_12
#define PIN_CAN_RX               GPIOA, GPIO_PIN_11
#define PIN_CAN_STBY              GPIOC, GPIO_PIN_4   // TJA1051 Standby

// -- UART (调试)
#define PIN_UART_TX              GPIOA, GPIO_PIN_2
#define PIN_UART_RX              GPIOA, GPIO_PIN_3
#define UART_BAUDRATE            921600

// -- 安全
#define PIN_EMERGENCY_STOP       GPIOC, GPIO_PIN_13   // 急停按钮 (低有效)
#define PIN_LED_STATUS           GPIOC, GPIO_PIN_14
#define PIN_LED_FAULT            GPIOC, GPIO_PIN_15

// ============================================================================
// 10. 系统模式枚举
// ============================================================================
enum SystemMode {
    MODE_INIT       = 0,   // 初始化中
    MODE_IDLE       = 1,   // 待命 (电机未使能)
    MODE_STANDBY    = 2,   // 待机 (电机使能但无输出)
    MODE_WALK       = 3,   // 行走辅助
    MODE_RUN        = 4,   // 跑步辅助
    MODE_STAIR_UP   = 5,   // 上楼梯
    MODE_STAIR_DOWN = 6,   // 下楼梯
    MODE_SQUAT      = 7,   // 深蹲/负重辅助
    MODE_STAND       = 8,   // 站立保持
    MODE_CUSTOM     = 9,   // 自定义
    MODE_FAULT      = 10,  // 故障
    MODE_EMERGENCY  = 11,  // 急停
};

enum GaitPhase {
    GAIT_STANCE     = 0,   // 支撑相
    GAIT_HEEL_OFF   = 1,   // 脚跟离地
    GAIT_SWING      = 2,   // 摆动相
    GAIT_HEEL_STRIKE = 3,  // 脚跟触地
};

#endif // EXO_CONFIG_H
