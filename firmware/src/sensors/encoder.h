/**
 * AS5047P 14-bit 磁编码器驱动
 *
 * 读取电机转子绝对角度，支持最高 28000 RPM
 */

#ifndef EXO_ENCODER_H
#define EXO_ENCODER_H

#include <stdint.h>

struct EncoderData {
    float   angle_rad;        // 绝对角度 (0 ~ 2π)
    float   velocity_rads;    // 角速度 (rad/s), 滤波后
    int32_t raw_ticks;        // 原始计数 (0~16383)
    uint8_t error_flags;      // 错误标志
};

class AS5047P {
public:
    bool begin();
    bool read(EncoderData& data);
    bool readAngleRaw(uint16_t& angle);
    bool readVelocityRaw(uint16_t& vel);
    bool checkErrors();

    float ticksToRadians(uint16_t ticks) const {
        return ticks * (6.283185307f / 16384.0f);
    }

private:
    uint16_t readSPI(uint16_t cmd);
    void     writeSPI(uint16_t cmd, uint16_t data);

    float    _lastAngle  = 0;
    float    _velocity   = 0;
    uint32_t _lastReadUs = 0;

    static constexpr uint16_t CMD_READ   = 0x4000;   // bit14=1 read
    static constexpr uint16_t CMD_WRITE  = 0x0000;
    static constexpr uint16_t REG_ERRFL   = 0x0001;
    static constexpr uint16_t REG_ANGLEUNC = 0x3FFE; // 未校正角度
    static constexpr uint16_t REG_ANGLECOM = 0x3FFF; // 校正后角度 (推荐)
    static constexpr uint16_t REG_VELOCITY = 0x3FFD; // 角速度
};

#endif
