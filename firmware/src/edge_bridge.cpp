#include "edge_bridge.h"
#include <string.h>

extern "C" {
    extern void spi_dma_transfer(uint8_t* tx, uint8_t* rx, uint16_t len);
}

void EdgeBridge::begin() {
    _rxSeq = 0;
}

bool EdgeBridge::sendStatus(const EdgeStatusPayload& status,
                             const EdgeJointData* joints, uint8_t count) {
    uint8_t txBuf[1024];
    uint16_t totalLen = 0;

    EdgePacketHeader hdr;
    hdr.magic = EDGE_PACKET_MAGIC;
    hdr.cmd = EDGE_CMD_GET_DATA;
    hdr.seq = _rxSeq;
    hdr.payloadLen = sizeof(EdgeStatusPayload) + count * sizeof(EdgeJointData);

    memcpy(txBuf, &hdr, sizeof(hdr));
    totalLen += sizeof(hdr);

    memcpy(txBuf + totalLen, &status, sizeof(status));
    totalLen += sizeof(status);

    for (uint8_t i = 0; i < count; i++) {
        memcpy(txBuf + totalLen, &joints[i], sizeof(EdgeJointData));
        totalLen += sizeof(EdgeJointData);
    }

    // CRC16
    uint16_t crc = crc16(txBuf + sizeof(EdgePacketHeader),
                         totalLen - sizeof(EdgePacketHeader));
    EdgePacketHeader* hdrPtr = (EdgePacketHeader*)txBuf;
    hdrPtr->crc = crc;

    return _transfer(txBuf, nullptr, totalLen);
}

bool EdgeBridge::pollCommand(uint8_t& cmd, uint8_t* payload, uint16_t& len) {
    // SPI 从机模式: SoM 发起传输时中断触发
    // 这里简化为轮询方式，实际用DMA+中断
    uint8_t rxBuf[256] = {0};
    uint8_t txBuf[256] = {0};

    if (!_transfer(txBuf, rxBuf, 256)) return false;

    EdgePacketHeader* hdr = (EdgePacketHeader*)rxBuf;
    if (hdr->magic != EDGE_PACKET_MAGIC) return false;
    if (hdr->payloadLen > 240) return false;

    // CRC 校验
    uint16_t calcCrc = crc16(rxBuf + sizeof(EdgePacketHeader), hdr->payloadLen);
    if (calcCrc != hdr->crc) return false;

    cmd = hdr->cmd;
    len = hdr->payloadLen;
    if (payload && len > 0) {
        memcpy(payload, rxBuf + sizeof(EdgePacketHeader), len);
    }

    _rxSeq = hdr->seq + 1;
    return true;
}

bool EdgeBridge::_transfer(uint8_t* tx, uint8_t* rx, uint16_t len) {
    spi_dma_transfer(tx, rx, len);
    return true;
}

uint16_t EdgeBridge::crc16(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
    }
    return crc;
}
