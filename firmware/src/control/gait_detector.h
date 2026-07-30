/**
 * 步态相位检测器
 *
 * 基于 IMU 角速度 + 编码器角度 + 足底压力传感器
 * 使用有限状态机检测: 站立相 → 脚跟离地 → 摆动相 → 脚跟触地
 */

#ifndef EXO_GAIT_DETECTOR_H
#define EXO_GAIT_DETECTOR_H

#include <stdint.h>
#include "config.h"

struct GaitInfo {
    GaitPhase phase;
    float     phaseProgress;       // 0.0 ~ 1.0, 当前相位进度
    float     cycleTimeMs;         // 当前步态周期时长
    float     stanceRatio;         // 支撑相占比 (0~1)
    uint32_t  stepCount;           // 步数计数
    bool      isLeftLeg;           // 左腿?
};

class GaitDetector {
public:
    GaitDetector(bool leftLeg);

    GaitInfo update(float kneeAngle, float kneeAngVel,
                    float hipAngle, float hipAngVel,
                    float fsrPressure);

    GaitPhase getPhase()     const { return _gait.phase; }
    float     getProgress()  const { return _gait.phaseProgress; }
    uint32_t  getStepCount() const { return _gait.stepCount; }
    void      reset();

private:
    void _transitionTo(GaitPhase newPhase);

    GaitInfo  _gait;
    bool      _isLeft;

    // 平滑滤波器
    float     _angleWindow[GAIT_SMOOTH_WINDOW];
    float     _velWindow[GAIT_SMOOTH_WINDOW];
    uint8_t   _windowIdx;
    float     _smoothAngle;
    float     _smoothVel;

    // 内部状态
    uint32_t  _phaseEnterTime;
    float     _minAngleInPhase;
    float     _maxAngleInPhase;
    bool      _fsrActive;
};

#endif
