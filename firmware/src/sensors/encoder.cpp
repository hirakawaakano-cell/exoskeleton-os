#include "encoder.h"

extern "C" {
    extern void spi_select(void);
    extern void spi_deselect(void);
    extern uint16_t spi_transfer16(uint16_t tx);
    extern uint32_t micros(void);
}

bool AS5047P::begin() {
    // AS5047P 上电后默认处于 SPI 模式即可
    // 检查: 读 angle com register — 应返回有效角度值
    uint16_t angle = 0;
    for (int i = 0; i < 5; i++) {
        angle = readSPI(CMD_READ | REG_ANGLECOM);
        if ((angle & 0x4000) == 0) break;  // bit14=0 → 有效数据
    }
    _lastAngle = ticksToRadians(angle & 0x3FFF);
    _lastReadUs = micros();
    return true;
}

bool AS5047P::read(EncoderData& data) {
    uint16_t raw = readSPI(CMD_READ | REG_ANGLECOM);
    if (raw & 0x4000) {  // 错误标志
        data.error_flags = (raw >> 8) & 0x0F;
        return false;
    }

    uint32_t now = micros();
    float dt = (now - _lastReadUs) * 1e-6f;
    _lastReadUs = now;

    uint16_t ticks = raw & 0x3FFF;  // 低14位
    float angle = ticksToRadians(ticks);

    // 角度差 (处理过零点)
    float diff = angle - _lastAngle;
    if (diff > 3.14159f)  diff -= 6.283185f;
    if (diff < -3.14159f) diff += 6.283185f;

    // 角速度计算 (一阶低通滤波)
    if (dt > 0.00001f && dt < 0.1f) {
        float rawVel = diff / dt;
        _velocity = _velocity * 0.7f + rawVel * 0.3f;
    }

    data.angle_rad   = angle;
    data.velocity_rads = _velocity;
    data.raw_ticks   = ticks;
    data.error_flags = 0;
    _lastAngle       = angle;

    return true;
}

bool AS5047P::readAngleRaw(uint16_t& angle) {
    uint16_t raw = readSPI(CMD_READ | REG_ANGLEUNC);
    angle = raw & 0x3FFF;
    return (raw & 0x4000) == 0;
}

bool AS5047P::readVelocityRaw(uint16_t& vel) {
    uint16_t raw = readSPI(CMD_READ | REG_VELOCITY);
    vel = raw & 0x3FFF;
    return (raw & 0x4000) == 0;
}

bool AS5047P::checkErrors() {
    uint16_t err = readSPI(CMD_READ | REG_ERRFL);
    return (err & 0x3FFF) != 0;
}

uint16_t AS5047P::readSPI(uint16_t cmd) {
    spi_select();
    uint16_t result = spi_transfer16(cmd);
    spi_deselect();
    return result;
}

void AS5047P::writeSPI(uint16_t cmd, uint16_t data) {
    spi_select();
    spi_transfer16(cmd);
    spi_transfer16(data);
    spi_deselect();
}
