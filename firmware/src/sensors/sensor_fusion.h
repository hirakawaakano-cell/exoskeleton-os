/**
 * Madgwick AHRS 姿态融合算法
 *
 * 将陀螺仪(3轴) + 加速度计(3轴) → 四元数/欧拉角
 * 适合外骨骼关节级的姿态估计
 */

#ifndef EXO_SENSOR_FUSION_H
#define EXO_SENSOR_FUSION_H

#include <stdint.h>

struct Quaternion {
    float w, x, y, z;
};

struct EulerAngles {
    float roll;     // rad
    float pitch;    // rad
    float yaw;      // rad (仅当有磁力计时可用)
};

class SensorFusion {
public:
    SensorFusion(float sampleFreqHz = 1000.0f);

    void update(float gx, float gy, float gz,       // gyro rad/s
                float ax, float ay, float az,        // accel m/s²
                float mx = 0, float my = 0, float mz = 0); // mag μT (可选)

    void updateIMU(float gx, float gy, float gz,
                   float ax, float ay, float az);

    void reset();
    void setBeta(float b) { _beta = b; }

    Quaternion  getQuaternion() const { return _q; }
    EulerAngles getEuler()      const { return _euler; }
    float getRoll()             const { return _euler.roll; }
    float getPitch()            const { return _euler.pitch; }
    float getYaw()              const { return _euler.yaw; }

private:
    void quaternionToEuler();

    Quaternion  _q = {1.0f, 0.0f, 0.0f, 0.0f};
    EulerAngles _euler = {0, 0, 0};
    float       _samplePeriod;  // seconds
    float       _beta;          // filter gain (0.03 ~ 0.1)
};

#endif
