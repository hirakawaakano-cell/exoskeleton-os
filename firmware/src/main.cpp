/**
 * Exoskeleton-OS 主入口
 *
 * 多任务实时控制架构 (基于 FreeRTOS)
 *
 * 任务分配:
 *   TASK_CURRENT_LOOP  (10kHz)   - 电流采样 + FOC + SVPWM
 *   TASK_POSITION_LOOP (1kHz)    - 位置/力控制 + 导纳控制 + 步态检测
 *   TASK_CAN_COMM      (event)   - CAN通信处理
 *   TASK_STATE_MACHINE (100Hz)   - 状态机/安全监控
 *   TASK_EDGE_BRIDGE   (100Hz)   - 上位机SPI通信
 *   TASK_UART_MONITOR  (10Hz)    - 串口调试
 */

#include "config.h"
#include "sensors/imu.h"
#include "sensors/encoder.h"
#include "sensors/sensor_fusion.h"
#include "motors/motor_driver.h"
#include "motors/pid_controller.h"
#include "motors/foc_control.h"
#include "control/gait_detector.h"
#include "control/admittance_control.h"
#include "control/state_machine.h"
#include "comm/can_protocol.h"
#include "comm/uart_protocol.h"
#include "edge_bridge.h"
#include <math.h>

// FreeRTOS (HAL抽象)
extern "C" {
    #include "FreeRTOS.h"
    #include "task.h"
    #include "queue.h"
    #include "semphr.h"

    uint32_t HAL_GetTick(void);
    void HAL_Delay(uint32_t ms);
}

// ============================================================================
// 全局对象
// ============================================================================
static ICM20948         imu;
static AS5047P          encoder;
static SensorFusion     fusion(IMU_SAMPLE_HZ);
static MotorDriver      motor;
static GaitDetector     gait(false);  // 右腿=R, 左腿=L
static AdmittanceControl admittance;
static StateMachine     fsm;
static CANProtocol      can;
static UARTProtocol     uart;
static EdgeBridge       edgeBridge;

static PIDController pidPosition(PID_POS_P, PID_POS_I, PID_POS_D,
                                  1.0f / POSITION_LOOP_HZ);
static PIDController pidVelocity(PID_VEL_P, PID_VEL_I, PID_VEL_D,
                                  1.0f / POSITION_LOOP_HZ);

// 线程安全数据
static SemaphoreHandle_t dataMutex;
static float jointAngle    = 0;
static float jointVelocity = 0;
static float jointTorque   = 0;
static float motorCurrent  = 0;
static float motorTemp     = 0;
static float busVoltage    = 0;
static float elecAngle     = 0;
static uint32_t sysTick    = 0;

static volatile bool motorEnabled = false;
static volatile float targetTorque = 0;
static volatile float targetPosition = 0;
static volatile float assistLevel = 0.5f;   // 0~1.0

// ============================================================================
// 任务: 电流环 10kHz (最高优先级)
// ============================================================================
static void TaskCurrentLoop(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(0.1f);  // 0.1ms = 10kHz

    while (1) {
        if (motorEnabled) {
            xSemaphoreTake(dataMutex, portMAX_DELAY);
            float torqueCmd = targetTorque;
            float eAngle    = elecAngle;
            float vBus      = busVoltage;
            xSemaphoreGive(dataMutex);

            motor.setTorque(torqueCmd, 1.0f / MOTOR_KV * 0.0955f,  // Kt = 9.55/KV
                           eAngle, vBus);
        }
        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 任务: 位置/力环 1kHz (核心控制算法)
// ============================================================================
static void TaskPositionLoop(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);

    IMUData imuData;
    EncoderData encData;
    uint32_t loopCount = 0;

    while (1) {
        // ---- 传感器读取 ----
        imu.read(imuData);
        encoder.read(encData);

        // 姿态融合
        fusion.updateIMU(imuData.gyro[0], imuData.gyro[1], imuData.gyro[2],
                          imuData.accel[0], imuData.accel[1], imuData.accel[2]);

        float roll = fusion.getRoll();  // 对于矢状面关节 (膝/髋), 关注 pitch

        // 电角度
        float mechAngle = encData.angle_rad;
        float elecAngleRaw = mechAngle * MOTOR_POLE_PAIRS;

        xSemaphoreTake(dataMutex, portMAX_DELAY);
        jointAngle    = mechAngle;
        jointVelocity = encData.velocity_rads;
        elecAngle     = fmodf(elecAngleRaw, 6.283185f);
        xSemaphoreGive(dataMutex);

        // ---- 导纳控制 (如果有交互力传感器) ----
        float interactionForce = 0;  // TODO: 从力传感器读取
        float admittanceOffset = admittance.update(interactionForce, 0.001f);

        // ---- 步态检测 ----
        GaitInfo gaitInfo = gait.update(mechAngle, encData.velocity_rads,
                                         0, 0,    // 髋关节角度 (从CAN获取)
                                         0);       // 足底压力 (ADC读取)

        // ---- 力矩前馈查表 (简化) ----
        float gaitAssistTorque = 0;
        switch (gaitInfo.phase) {
            case GAIT_STANCE:
                gaitAssistTorque = MAX_TORQUE_NM * 0.3f * assistLevel;
                break;
            case GAIT_SWING:
                gaitAssistTorque = MAX_TORQUE_NM * 0.05f * assistLevel;
                break;
            case GAIT_HEEL_OFF:
                gaitAssistTorque = MAX_TORQUE_NM * 0.6f * assistLevel;
                break;
            case GAIT_HEEL_STRIKE:
                gaitAssistTorque = MAX_TORQUE_NM * 0.45f * assistLevel;
                break;
        }

#if NODE_IS_MASTER
        // 主控不下发电机关联命令
#else
        // ---- 位置环 PID + 速度环 PID (级联) ----
        if (fsm.getMode() == MODE_WALK || fsm.getMode() == MODE_RUN) {
            // 位置跟踪模式: 跟踪预设轨迹 + 导纳修正
            float posRef = targetPosition + admittanceOffset;
            float velRef = pidPosition.update(posRef, mechAngle);

            // 速度前馈 (从步态查表)
            float torqueTotal = pidVelocity.update(velRef, encData.velocity_rads);
            torqueTotal += gaitAssistTorque;

            // 力矩限幅
            if (torqueTotal >  MAX_TORQUE_NM) torqueTotal =  MAX_TORQUE_NM;
            if (torqueTotal < -MAX_TORQUE_NM) torqueTotal = -MAX_TORQUE_NM;

            xSemaphoreTake(dataMutex, portMAX_DELAY);
            targetTorque = torqueTotal;
            xSemaphoreGive(dataMutex);
        }
#endif

        loopCount++;
        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 任务: CAN通信
// ============================================================================
static void TaskCANComm(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1);

    uint32_t heartbeatCount = 0;

    // 接收回调 (力矩指令)
    can.setOnCommand([](uint8_t src, CanCmdTorque& cmd) {
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        targetTorque = cmd.torque;
        xSemaphoreGive(dataMutex);
    });

    // 接收回调 (位置指令)
    can.setOnPosition([](uint8_t src, CanCmdPosition& cmd) {
        xSemaphoreTake(dataMutex, portMAX_DELAY);
        targetPosition = cmd.targetAngle;
        xSemaphoreGive(dataMutex);
    });

    while (1) {
        can.poll();

        // 心跳 (10Hz)
        heartbeatCount++;
        if (heartbeatCount >= 100) {
            heartbeatCount = 0;
            CanHeartbeat hb;
            hb.nodeId = NODE_ID;
            hb.mode = (uint8_t)fsm.getMode();
            hb.faultCode = fsm.getState().faultCode;
            hb.busVoltage = busVoltage;
            hb.cpuTemp = motorTemp;
            hb.uptime = HAL_GetTick();
            hb.fwVersion = 0x0100;
            can.sendHeartbeat(hb);
        }

        // 反馈数据 (1kHz)
        CanFeedback fb;
        fb.angle       = jointAngle;
        fb.velocity    = jointVelocity;
        fb.torque      = targetTorque;
        fb.current     = motorCurrent;
        fb.motorTemp   = motorTemp;
        fb.busVoltage  = busVoltage;
        fb.gaitPhase   = (uint8_t)gait.getPhase();
        fb.errorFlags  = 0;
        can.sendFeedback(fb);

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 任务: 状态机 / 安全监控
// ============================================================================
static void TaskStateMachine(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10);  // 100Hz

    while (1) {
        uint32_t now = HAL_GetTick();
        fsm.tick(now);

        // 故障检查
        bool canTimeout = false;  // TODO: 检查最后CAN消息时间
        bool imuFault = !imu.isCalibrated();
        fsm.checkFaults(busVoltage, motorTemp, canTimeout, imuFault);

        // 如果故障, 立即停止电机
        if (fsm.isFaulted()) {
            motorEnabled = false;
            motor.disable();
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 任务: 上位机SPI通信桥
// ============================================================================
static void TaskEdgeBridge(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(EDGE_SPI_SYNC_PERIOD_MS);

    while (1) {
        EdgeStatusPayload status;
        status.batteryVoltage = busVoltage;
        status.batteryPercent = (busVoltage - 36.0f) / (54.6f - 36.0f) * 100.0f;
        status.cpuTemp = motorTemp;
        status.systemMode = (uint8_t)fsm.getMode();
        status.jointCount = 1;
        status.faultCode = fsm.getState().faultCode;
        status.uptime = HAL_GetTick();

        EdgeJointData joint;
        joint.nodeId = NODE_ID;
        joint.angle = jointAngle;
        joint.velocity = jointVelocity;
        joint.torque = targetTorque;
        joint.motorTemp = motorTemp;
        joint.gaitPhase = (uint8_t)gait.getPhase();
        joint.statusFlags = motorEnabled ? 0x01 : 0x00;

        edgeBridge.sendStatus(status, &joint, 1);

        // 处理来自SoM的命令
        uint8_t cmd;
        uint8_t payload[240];
        uint16_t len;
        if (edgeBridge.pollCommand(cmd, payload, len)) {
            switch (cmd) {
                case EDGE_CMD_SET_MODE: {
                    if (len >= 1) {
                        SystemMode newMode = (SystemMode)payload[0];
                        fsm.transition(newMode);
                    }
                    break;
                }
                case EDGE_CMD_SET_ASSIST: {
                    if (len >= 1) {
                        assistLevel = payload[0] / 100.0f;
                    }
                    break;
                }
            }
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 任务: 串口调试终端
// ============================================================================
static void TaskUARTMonitor(void* arg) {
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(100);  // 10Hz

    while (1) {
        char cmd[64];
        if (uart.pollCommand(cmd, sizeof(cmd))) {
            // 简单命令解析
            if (cmd[0] == 'e') {
                motorEnabled = (cmd[2] == '1');
                if (motorEnabled) motor.enable();
                else motor.disable();
                uart.printf("Motor: %s\r\n", motorEnabled ? "ON" : "OFF");
            }
            else if (cmd[0] == 't') {
                float t = atof(cmd + 2);
                xSemaphoreTake(dataMutex, portMAX_DELAY);
                targetTorque = t;
                xSemaphoreGive(dataMutex);
                uart.printf("Torque set: %.2f Nm\r\n", t);
            }
            else if (cmd[0] == 'm') {
                int m = atoi(cmd + 2);
                fsm.transition((SystemMode)m);
                uart.printf("Mode: %d\r\n", m);
            }
            else if (cmd[0] == 'g') {
                uart.printf("Angle:%.3f Vel:%.3f Torque:%.2f Curr:%.2f Temp:%.1f V:%.1f\r\n",
                           jointAngle, jointVelocity, targetTorque,
                           motorCurrent, motorTemp, busVoltage);
            }
            else if (cmd[0] == 'x') {
                motorEnabled = false;
                motor.disable();
                uart.printf("STOP\r\n");
            }
            else if (cmd[0] == '?') {
                uart.printHelp();
            }
        }

        uart.sendTelemetry(jointAngle, jointVelocity, targetTorque,
                           motorCurrent, motorTemp, busVoltage,
                           (uint8_t)fsm.getMode(), (uint8_t)gait.getPhase());

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 硬件初始化
// ============================================================================
static void HAL_Init_Hardware() {
    // 时钟配置: HSE 8MHz → PLL → 170MHz (STM32G431)
    // GPIO, SPI, UART, CAN, TIM1(PWM), ADC 初始化
    // (具体实现见 HAL 自动生成的代码, 此处为骨架)
}

// ============================================================================
// 主函数
// ============================================================================
int main(void) {
    // 1. 硬件初始化
    HAL_Init_Hardware();

    // 2. 传感器初始化
    if (!imu.begin()) {
        while(1);  // 卡死, 红灯闪烁
    }
    imu.calibrate(200);

    encoder.begin();

    // 3. 电机初始化
    motor.begin();

    // 4. 通信初始化
    can.begin();
    uart.begin();
    edgeBridge.begin();

    // 5. PID 参数设置
    pidPosition.setLimits(-MAX_VELOCITY_RADS, MAX_VELOCITY_RADS, 5.0f);
    pidVelocity.setLimits(-MAX_TORQUE_NM, MAX_TORQUE_NM, 10.0f);

    // 6. 信号量
    dataMutex = xSemaphoreCreateMutex();

    // 7. 状态机 → 待命
    fsm.transition(MODE_IDLE);
    fsm.transition(MODE_STANDBY);

    uart.printf("\r\n=== Exoskeleton-OS ===\r\n");
    uart.printf("Node: %s (ID=%02X)\r\n", JOINT_NAME, NODE_ID);
    uart.printf("Ready.\r\n");

    // 8. 创建 FreeRTOS 任务
    xTaskCreate(TaskCurrentLoop,  "Current",  512, NULL, 6, NULL);
    xTaskCreate(TaskPositionLoop, "Position", 1024, NULL, 5, NULL);
    xTaskCreate(TaskCANComm,      "CAN",      512, NULL, 3, NULL);
    xTaskCreate(TaskStateMachine,  "Safety",  256, NULL, 4, NULL);
    xTaskCreate(TaskEdgeBridge,   "Edge",     512, NULL, 2, NULL);
    xTaskCreate(TaskUARTMonitor,  "UART",     512, NULL, 1, NULL);

    // 9. 启动调度器
    vTaskStartScheduler();

    while(1);  // 不应该到达这里
}
