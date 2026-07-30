/**
 * SPI 通信桥 (主控MCU ↔ 上位机SoM)
 *
 * SoM 通过此协议:
 *   - 读取所有关节的实时数据 (打包)
 *   - 下发模式切换指令
 *   - 下发OTA固件块
 *   - 获取日志数据
 */

#ifndef EXO_EDGE_BRIDGE_H
#define EXO_EDGE_BRIDGE_H

#include <stdint.h>
#include "config.h"

#define EDGE_PACKET_MAGIC   0xE5E0
#define EDGE_MAX_JOINTS     24

#pragma pack(push, 1)

struct EdgePacketHeader {
    uint16_t magic;
    uint8_t  cmd;
    uint8_t  seq;
    uint16_t payloadLen;
    uint16_t crc;
};

struct EdgeStatusPayload {
    float batteryVoltage;
    float batteryPercent;
    float cpuTemp;
    uint8_t systemMode;
    uint8_t jointCount;
    uint16_t faultCode;
    uint32_t uptime;
};

struct EdgeJointData {
    uint8_t  nodeId;
    float    angle;
    float    velocity;
    float    torque;
    float    motorTemp;
    uint8_t  gaitPhase;
    uint8_t  statusFlags;
};

struct EdgeSyncPacket {
    EdgePacketHeader header;
    EdgeStatusPayload status;
    EdgeJointData joints[EDGE_MAX_JOINTS];
};

// 命令 (SoM → MCU)
enum EdgeCommand {
    EDGE_CMD_PING      = 0x01,
    EDGE_CMD_GET_DATA  = 0x02,
    EDGE_CMD_SET_MODE  = 0x10,
    EDGE_CMD_SET_ASSIST = 0x11,
    EDGE_CMD_OTA_BLOCK = 0x20,
    EDGE_CMD_OTA_FLASH = 0x21,
    EDGE_CMD_GET_LOGS  = 0x30,
    EDGE_CMD_REBOOT    = 0xFF,
};

#pragma pack(pop)

class EdgeBridge {
public:
    void begin();

    // MCU → SoM: 发送系统状态
    bool sendStatus(const EdgeStatusPayload& status,
                    const EdgeJointData* joints, uint8_t count);

    // SoM → MCU: 轮询命令
    bool pollCommand(uint8_t& cmd, uint8_t* payload, uint16_t& len);

    // 辅助
    static uint16_t crc16(const uint8_t* data, uint16_t len);

private:
    bool _transfer(uint8_t* tx, uint8_t* rx, uint16_t len);
    uint8_t _rxSeq;
};

#endif
