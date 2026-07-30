/**
 * ICM-20948 9轴IMU驱动
 *
 * 支持加速度计、陀螺仪、磁力计数据读取，SPI接口
 */

#ifndef EXO_IMU_H
#define EXO_IMU_H

#include <stdint.h>

struct IMUData {
    float accel[3];       // m/s²
    float gyro[3];        // rad/s
    float mag[3];         // μT
    float temperature;    // °C
    uint32_t timestamp_ms;
};

class ICM20948 {
public:
    bool begin();                         // 初始化传感器
    bool read(IMUData& data);             // 读取全部数据
    bool calibrate(uint16_t samples = 200); // 校准 (静止时调用)
    bool isCalibrated() const { return _calibrated; }

private:
    void writeRegister(uint8_t reg, uint8_t val);
    uint8_t readRegister(uint8_t reg);
    void readRegisters(uint8_t reg, uint8_t* buf, uint8_t len);
    void selectBank(uint8_t bank);

    float _gyroBias[3]  = {0, 0, 0};
    float _accelBias[3] = {0, 0, 0};
    bool  _calibrated    = false;

    static constexpr float GYRO_SCALE   = 1.0f / 131.0f  * 0.0174533f; // LSB→rad/s (±250dps)
    static constexpr float ACCEL_SCALE  = 1.0f / 16384.0f * 9.80665f;  // LSB→m/s² (±2g)
    static constexpr float MAG_SCALE    = 0.15f;                         // μT/LSB
};

#endif
