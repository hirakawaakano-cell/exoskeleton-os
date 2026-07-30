/**
 * CAN FD 通信协议栈
 *
 * 定义外骨骼系统内所有 CAN 消息格式和编解码
 */

#ifndef EXO_CAN_PROTOCOL_H
#define EXO_CAN_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#pragma pack(push, 1)

// ---- CAN ID 结构 ----
struct CanId {
    uint8_t  priority  : 3;
    uint8_t  type      : 3;
    uint8_t  srcNode   : 5;
    uint8_t  dstNode   : 5;
    uint16_t msgId     : 13;
};

union CanIdU {
    struct CanId fields;
    uint32_t raw;
};

// ---- 命令帧 (Type=1) ----
struct CanCmdPosition {
    float targetAngle;       // rad
    float targetVelocity;    // rad/s
    float feedforwardTorque; // Nm
};

struct CanCmdTorque {
    float torque;    // Nm
    float velocityLimit;
};

struct CanCmdMode {
    uint8_t mode;      // SystemMode enum
    uint8_t param;
};

// ---- 反馈帧 (Type=2) ----
struct CanFeedback {
    float angle;           // rad
    float velocity;        // rad/s
    float torque;          // Nm (估算)
    float current;         // A
    float motorTemp;       // °C
    float busVoltage;      // V
    uint8_t gaitPhase;
    uint8_t errorFlags;
};

struct CanFeedbackIMU {
    float roll, pitch, yaw;  // rad
    float gyro[3];            // rad/s
    float accel[3];           // m/s²
};

// ---- 配置帧 (Type=3) ----
struct CanConfigPID {
    float kp, ki, kd;
    uint8_t loopType;  // 0=位置, 1=速度, 2=电流
};

struct CanConfigAdmittance {
    float mass, damping, stiffness;
};

// ---- 心跳帧 (Type=5) ----
struct CanHeartbeat {
    uint8_t  nodeId;
    uint8_t  mode;
    uint16_t faultCode;
    float    busVoltage;
    float    cpuTemp;
    uint32_t uptime;
    uint16_t fwVersion;
};

// ---- 同步帧 (Type=6) ----
struct CanSync {
    uint64_t timestampUs;   // 主控时间戳
    uint8_t  syncCounter;   // 滚动计数 (防丢帧)
};

// ---- 固件块 (Type=4) ----
struct CanOTABlock {
    uint32_t address;
    uint16_t size;           // 本块数据大小
    uint16_t crc;
    uint8_t  data[52];       // CAN FD 64B - header 12B = 52B payload
};

#pragma pack(pop)

class CANProtocol {
public:
    void begin();

    // 发送
    bool sendCommand(uint8_t dst, const CanCmdTorque& cmd);
    bool sendCommand(uint8_t dst, const CanCmdPosition& cmd);
    bool sendFeedback(const CanFeedback& fb);
    bool sendFeedbackIMU(const CanFeedbackIMU& imu);
    bool sendHeartbeat(const CanHeartbeat& hb);
    bool sendSync(const CanSync& sync);
    bool sendOTABlock(uint8_t dst, const CanOTABlock& block);
    bool sendConfigPID(uint8_t dst, const CanConfigPID& cfg);
    bool sendEmergency(uint8_t dst, uint8_t reason);

    // 接收
    bool poll();  // 在循环中调用
    void setOnCommand(void (*cb)(uint8_t src, CanCmdTorque&)) { _onCmdTorque = cb; }
    void setOnPosition(void (*cb)(uint8_t src, CanCmdPosition&)) { _onCmdPos = cb; }
    void setOnConfig(void (*cb)(uint8_t src, CanConfigPID&)) { _onCfgPID = cb; }

private:
    void _sendFrame(CanIdU id, const uint8_t* data, uint8_t len);

    static uint32_t _makeId(uint8_t prio, uint8_t type,
                            uint8_t src, uint8_t dst, uint16_t msg);

    void (*_onCmdTorque)(uint8_t src, CanCmdTorque&) = nullptr;
    void (*_onCmdPos)(uint8_t src, CanCmdPosition&) = nullptr;
    void (*_onCfgPID)(uint8_t src, CanConfigPID&) = nullptr;
};

#endif
