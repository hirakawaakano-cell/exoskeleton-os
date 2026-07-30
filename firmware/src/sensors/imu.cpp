#include "imu.h"
#include <string.h>

// SPI 底层函数 (需根据MCU HAL适配)
extern "C" {
    extern void spi_transfer(uint8_t* tx, uint8_t* rx, uint16_t len);
    extern void delay_ms(uint32_t ms);
}

#define IMU_ADDR   0x68   // 7-bit address (ICM-20948 default when AD0=0)
#define REG_BANK_SEL  0x7F

// Bank 0 registers
#define REG_WHO_AM_I   0x00
#define REG_USER_CTRL  0x03
#define REG_PWR_MGMT_1 0x06
#define REG_PWR_MGMT_2 0x07
#define REG_INT_STATUS  0x19
#define REG_ACCEL_XOUT_H 0x2D
#define REG_GYRO_XOUT_H  0x33
#define REG_TEMP_OUT_H   0x39

// Bank 2 registers
#define REG_GYRO_CONFIG_1  0x01
#define REG_ACCEL_CONFIG   0x14

// Bank 3 registers
#define REG_I2C_MST_CTRL   0x01

bool ICM20948::begin() {
    // 1. 复位
    selectBank(0);
    writeRegister(REG_PWR_MGMT_1, 0x80);  // Device Reset
    delay_ms(100);

    // 2. 检查设备ID
    uint8_t whoami = readRegister(REG_WHO_AM_I);
    if (whoami != 0xEA) return false;     // ICM-20948 = 0xEA

    // 3. 唤醒 + 选择时钟源
    writeRegister(REG_PWR_MGMT_1, 0x01);  // Auto select clock, sleep off
    delay_ms(10);

    // 4. 关闭I2C直通 (释放SPI)
    writeRegister(REG_INT_STATUS, 0x00);   // no interrupts
    selectBank(3);
    writeRegister(REG_I2C_MST_CTRL, 0x00);  // disable I2C master

    // 5. 配置陀螺仪: ±250dps, DLPF
    selectBank(2);
    writeRegister(REG_GYRO_CONFIG_1, (0x00 << 1) | 0x06);  // 250dps, DLPF BW=3600/(1+6)=361Hz
    writeRegister(REG_ACCEL_CONFIG, (0x00 << 1) | 0x06);   // ±2g, DLPF

    // 6. 使能加速度计和陀螺仪
    selectBank(0);
    writeRegister(REG_PWR_MGMT_2, 0x00);  // 全部开启

    delay_ms(10);
    return true;
}

bool ICM20948::read(IMUData& data) {
    selectBank(0);

    uint8_t buf[14 + 2 + 6];  // accel(6) + temp(2) + gyro(6) + mag(optional)
    readRegisters(REG_ACCEL_XOUT_H, buf, 14);

    int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t tp = (int16_t)((buf[6] << 8) | buf[7]);
    int16_t gx = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t gy = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gz = (int16_t)((buf[12] << 8) | buf[13]);

    data.accel[0] = ax * ACCEL_SCALE - _accelBias[0];
    data.accel[1] = ay * ACCEL_SCALE - _accelBias[1];
    data.accel[2] = az * ACCEL_SCALE - _accelBias[2];

    data.gyro[0]  = gx * GYRO_SCALE  - _gyroBias[0];
    data.gyro[1]  = gy * GYRO_SCALE  - _gyroBias[1];
    data.gyro[2]  = gz * GYRO_SCALE  - _gyroBias[2];

    data.temperature = (tp / 333.87f) + 21.0f;  // ℃

    // 磁力计 (Bank 0 → 需先读取 EXT_SENS_DATA, 或直接读 AK09916 via I2C master)
    // 简化处理: 不读磁力计 (关节IMU主要用于陀螺仪+加速度计)
    data.mag[0] = data.mag[1] = data.mag[2] = 0;

    return true;
}

bool ICM20948::calibrate(uint16_t samples) {
    float gSum[3] = {0, 0, 0};
    float aSum[3] = {0, 0, 0};

    for (uint16_t i = 0; i < samples; i++) {
        IMUData d;
        // 直接读取寄存器 (不使用已校准的读取)
        selectBank(0);
        uint8_t buf[12];
        readRegisters(REG_ACCEL_XOUT_H, buf, 12);

        int16_t ax = (int16_t)((buf[0] << 8) | buf[1]);
        int16_t ay = (int16_t)((buf[2] << 8) | buf[3]);
        int16_t az = (int16_t)((buf[4] << 8) | buf[5]);
        int16_t gx = (int16_t)((buf[6] << 8) | buf[7]);
        int16_t gy = (int16_t)((buf[8] << 8) | buf[9]);
        int16_t gz = (int16_t)((buf[10] << 8) | buf[11]);

        gSum[0] += gx; gSum[1] += gy; gSum[2] += gz;
        aSum[0] += ax; aSum[1] += ay; aSum[2] += az;

        delay_ms(2);
    }

    _gyroBias[0]  = (gSum[0] / samples) * GYRO_SCALE;
    _gyroBias[1]  = (gSum[1] / samples) * GYRO_SCALE;
    _gyroBias[2]  = (gSum[2] / samples) * GYRO_SCALE;
    _accelBias[0] = (aSum[0] / samples) * ACCEL_SCALE;
    _accelBias[1] = (aSum[1] / samples) * ACCEL_SCALE;
    // Z轴不校准 (保留重力分量用于倾角计算)
    _accelBias[2] = (aSum[2] / samples) * ACCEL_SCALE - 9.80665f;

    _calibrated = true;
    return true;
}

void ICM20948::selectBank(uint8_t bank) {
    writeRegister(REG_BANK_SEL, (bank & 0x03) << 4);
}

void ICM20948::writeRegister(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = {reg, val};
    spi_transfer(tx, nullptr, 2);
}

uint8_t ICM20948::readRegister(uint8_t reg) {
    uint8_t tx[2] = {(uint8_t)(reg | 0x80), 0x00};
    uint8_t rx[2];
    spi_transfer(tx, rx, 2);
    return rx[1];
}

void ICM20948::readRegisters(uint8_t reg, uint8_t* buf, uint8_t len) {
    uint8_t* tx = new uint8_t[len + 1];
    tx[0] = reg | 0x80;
    memset(tx + 1, 0, len);
    uint8_t* rx = new uint8_t[len + 1];
    spi_transfer(tx, rx, len + 1);
    memcpy(buf, rx + 1, len);
    delete[] tx;
    delete[] rx;
}
