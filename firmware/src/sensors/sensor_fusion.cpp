#include "sensor_fusion.h"
#include <math.h>

SensorFusion::SensorFusion(float sampleFreqHz)
    : _samplePeriod(1.0f / sampleFreqHz)
    , _beta(0.05f)
{}

void SensorFusion::updateIMU(float gx, float gy, float gz,
                              float ax, float ay, float az) {
    // 加速度归一化
    float norm = sqrtf(ax*ax + ay*ay + az*az);
    if (norm < 0.001f) return;
    ax /= norm; ay /= norm; az /= norm;

    // 梯度下降算法步
    float qw = _q.w, qx = _q.x, qy = _q.y, qz = _q.z;

    // 目标函数 f 对四元数的雅可比 (重力参考方向 [0,0,1])
    // 简化 Madgwick: 只用加速度计
    float f1 = 2.0f*(qx*qz - qw*qy) - ax;
    float f2 = 2.0f*(qw*qx + qy*qz) - ay;
    float f3 = 2.0f*(0.5f - qx*qx - qy*qy) - az;

    // 雅可比转置 × 目标函数
    float Jt_f1 = -2.0f*qy*f1 + 2.0f*qx*f2 + 0.0f*f3;
    float Jt_f2 =  2.0f*qz*f1 + 2.0f*qw*f2 - 4.0f*qx*f3;
    float Jt_f3 = -2.0f*qw*f1 + 2.0f*qz*f2 - 4.0f*qy*f3;
    float Jt_f4 =  2.0f*qx*f1 + 2.0f*qy*f2 + 0.0f*f3;

    // 归一化梯度
    float gradNorm = sqrtf(Jt_f1*Jt_f1 + Jt_f2*Jt_f2 + Jt_f3*Jt_f3 + Jt_f4*Jt_f4);
    if (gradNorm < 0.0001f) gradNorm = 1.0f;
    float step = _beta / gradNorm;

    // 根据梯度修正陀螺仪更新
    float qDot1 = 0.5f * (-qx*gx - qy*gy - qz*gz);
    float qDot2 = 0.5f * ( qw*gx + qz*gy - qy*gz);
    float qDot3 = 0.5f * ( qz*gx + qw*gy + qx*gz);
    float qDot4 = 0.5f * (-qy*gx + qx*gy + qw*gz);

    qw += (qDot1 - step * Jt_f1) * _samplePeriod;
    qx += (qDot2 - step * Jt_f2) * _samplePeriod;
    qy += (qDot3 - step * Jt_f3) * _samplePeriod;
    qz += (qDot4 - step * Jt_f4) * _samplePeriod;

    // 归一化四元数
    norm = sqrtf(qw*qw + qx*qx + qy*qy + qz*qz);
    _q.w = qw / norm;
    _q.x = qx / norm;
    _q.y = qy / norm;
    _q.z = qz / norm;

    quaternionToEuler();
}

void SensorFusion::update(float gx, float gy, float gz,
                           float ax, float ay, float az,
                           float mx, float my, float mz) {
    // 默认使用 IMU-only (忽略磁力计, 关节场景主要用陀螺仪+加速度计)
    (void)mx; (void)my; (void)mz;
    updateIMU(gx, gy, gz, ax, ay, az);
}

void SensorFusion::reset() {
    _q = {1.0f, 0.0f, 0.0f, 0.0f};
    _euler = {0, 0, 0};
}

void SensorFusion::quaternionToEuler() {
    float qw = _q.w, qx = _q.x, qy = _q.y, qz = _q.z;

    // Roll (x-axis rotation)
    float sinr_cosp = 2.0f * (qw*qx + qy*qz);
    float cosr_cosp = 1.0f - 2.0f * (qx*qx + qy*qy);
    _euler.roll = atan2f(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation)
    float sinp = 2.0f * (qw*qy - qz*qx);
    if (fabsf(sinp) >= 1.0f)
        _euler.pitch = copysignf(1.570796f, sinp);
    else
        _euler.pitch = asinf(sinp);

    // Yaw (z-axis rotation)
    float siny_cosp = 2.0f * (qw*qz + qx*qy);
    float cosy_cosp = 1.0f - 2.0f * (qy*qy + qz*qz);
    _euler.yaw = atan2f(siny_cosp, cosy_cosp);
}
