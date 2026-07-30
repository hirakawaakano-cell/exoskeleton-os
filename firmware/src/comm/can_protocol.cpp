#include "can_protocol.h"
#include "config.h"

extern "C" {
    extern bool can_send(uint32_t id, const uint8_t* data, uint8_t len);
    extern bool can_receive(uint32_t* id, uint8_t* data, uint8_t* len);
}

void CANProtocol::begin() {
    // CAN FD 初始化由 HAL 层完成
}

uint32_t CANProtocol::_makeId(uint8_t prio, uint8_t type,
                               uint8_t src, uint8_t dst, uint16_t msg) {
    CanIdU id;
    id.fields.priority = prio & 0x07;
    id.fields.type     = type & 0x07;
    id.fields.srcNode  = src  & 0x1F;
    id.fields.dstNode  = dst  & 0x1F;
    id.fields.msgId    = msg  & 0x1FFF;
    return id.raw;
}

void CANProtocol::_sendFrame(CanIdU id, const uint8_t* data, uint8_t len) {
    can_send(id.raw, data, len);
}

bool CANProtocol::sendCommand(uint8_t dst, const CanCmdTorque& cmd) {
    uint32_t id = _makeId(1, CAN_TYPE_COMMAND, NODE_ID, dst, 0x01);
    _sendFrame({id}, (const uint8_t*)&cmd, sizeof(cmd));
    return true;
}

bool CANProtocol::sendCommand(uint8_t dst, const CanCmdPosition& cmd) {
    uint32_t id = _makeId(1, CAN_TYPE_COMMAND, NODE_ID, dst, 0x02);
    _sendFrame({id}, (const uint8_t*)&cmd, sizeof(cmd));
    return true;
}

bool CANProtocol::sendFeedback(const CanFeedback& fb) {
    uint32_t id = _makeId(2, CAN_TYPE_FEEDBACK, NODE_ID, 0x00, 0x01);
    _sendFrame({id}, (const uint8_t*)&fb, sizeof(fb));
    return true;
}

bool CANProtocol::sendFeedbackIMU(const CanFeedbackIMU& imu) {
    uint32_t id = _makeId(2, CAN_TYPE_FEEDBACK, NODE_ID, 0x00, 0x02);
    _sendFrame({id}, (const uint8_t*)&imu, sizeof(imu));
    return true;
}

bool CANProtocol::sendHeartbeat(const CanHeartbeat& hb) {
    uint32_t id = _makeId(0, CAN_TYPE_HEARTBEAT, NODE_ID, 0x00, 0x00);
    _sendFrame({id}, (const uint8_t*)&hb, sizeof(hb));
    return true;
}

bool CANProtocol::sendSync(const CanSync& sync) {
    uint32_t id = _makeId(3, CAN_TYPE_SYNC, NODE_ID, 0x0F, 0x00);  // 广播
    _sendFrame({id}, (const uint8_t*)&sync, sizeof(sync));
    return true;
}

bool CANProtocol::sendEmergency(uint8_t dst, uint8_t reason) {
    uint32_t id = _makeId(0, CAN_TYPE_EMERGENCY, NODE_ID, dst, 0x00);
    uint8_t data[1] = {reason};
    _sendFrame({id}, data, 1);
    return true;
}

bool CANProtocol::sendConfigPID(uint8_t dst, const CanConfigPID& cfg) {
    uint32_t id = _makeId(4, CAN_TYPE_CONFIG, NODE_ID, dst, 0x01);
    _sendFrame({id}, (const uint8_t*)&cfg, sizeof(cfg));
    return true;
}

bool CANProtocol::sendOTABlock(uint8_t dst, const CanOTABlock& block) {
    uint32_t id = _makeId(0, CAN_TYPE_OTA, NODE_ID, dst, block.address >> 16);
    uint8_t payload[64];
    memcpy(payload, &block, sizeof(CanOTABlock));
    _sendFrame({id}, payload, sizeof(CanOTABlock));
    return true;
}

bool CANProtocol::poll() {
    uint32_t id;
    uint8_t data[64];
    uint8_t len;
    if (!can_receive(&id, &data, &len)) return false;

    CanIdU cid = {id};
    if (cid.fields.dstNode != NODE_ID && cid.fields.dstNode != 0x0F) return false;

    switch (cid.fields.type) {
        case CAN_TYPE_COMMAND: {
            if (cid.fields.msgId == 0x01 && len >= sizeof(CanCmdTorque) && _onCmdTorque) {
                CanCmdTorque cmd;
                memcpy(&cmd, data, sizeof(cmd));
                _onCmdTorque(cid.fields.srcNode, cmd);
            } else if (cid.fields.msgId == 0x02 && len >= sizeof(CanCmdPosition) && _onCmdPos) {
                CanCmdPosition cmd;
                memcpy(&cmd, data, sizeof(cmd));
                _onCmdPos(cid.fields.srcNode, cmd);
            }
            break;
        }
        case CAN_TYPE_CONFIG: {
            if (_onCfgPID && len >= sizeof(CanConfigPID)) {
                CanConfigPID cfg;
                memcpy(&cfg, data, sizeof(cfg));
                _onCfgPID(cid.fields.srcNode, cfg);
            }
            break;
        }
        case CAN_TYPE_EMERGENCY: {
            break;
        }
    }
    return true;
}
