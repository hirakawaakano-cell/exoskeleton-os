#include "gait_detector.h"
#include <string.h>
#include <math.h>

GaitDetector::GaitDetector(bool leftLeg)
    : _isLeft(leftLeg)
{
    reset();
}

GaitInfo GaitDetector::update(float kneeAngle, float kneeAngVel,
                               float hipAngle, float hipAngVel,
                               float fsrPressure) {
    // 滑动平均滤波器
    _angleWindow[_windowIdx] = kneeAngle;
    _velWindow[_windowIdx]   = kneeAngVel;
    _windowIdx = (_windowIdx + 1) % GAIT_SMOOTH_WINDOW;

    float sumA = 0, sumV = 0;
    for (int i = 0; i < GAIT_SMOOTH_WINDOW; i++) {
        sumA += _angleWindow[i];
        sumV += _velWindow[i];
    }
    _smoothAngle = sumA / GAIT_SMOOTH_WINDOW;
    _smoothVel   = sumV / GAIT_SMOOTH_WINDOW;

    // 足底压力判断
    bool fsrContact = (fsrPressure > GAIT_FSR_THRESHOLD);
    bool fsrRising  = fsrContact && !_fsrActive;
    bool fsrFalling = !fsrContact && _fsrActive;
    _fsrActive = fsrContact;

    // ---- 状态切换逻辑 ----
    switch (_gait.phase) {
        case GAIT_STANCE:
            // 脚跟离地条件: 膝关节快速屈曲 + 压力下降
            if (_smoothVel > GAIT_SWING_MIN_ANG_VEL && fsrFalling) {
                _transitionTo(GAIT_HEEL_OFF);
            }
            break;

        case GAIT_HEEL_OFF:
            // 进入摆动相: 压力完全消失 + 膝关节持续屈曲
            if (!fsrContact && _smoothVel > GAIT_SWING_MIN_ANG_VEL) {
                _transitionTo(GAIT_SWING);
            }
            // 如果压力重新出现 → 回到站立相 (假信号)
            else if (fsrRising) {
                _transitionTo(GAIT_STANCE);
            }
            break;

        case GAIT_SWING:
            // 脚跟触地: 压力突然出现 + 膝关节接近伸展
            if (fsrRising && kneeAngle > MIN_ANGLE_RAD * 0.7f) {
                _transitionTo(GAIT_HEEL_STRIKE);
                _gait.stepCount++;
            }
            break;

        case GAIT_HEEL_STRIKE:
            // 短暂过渡后进入站立相
            if (fsrContact) {
                _transitionTo(GAIT_STANCE);
            }
            break;
    }

    // ---- 相位进度计算 ----
    uint32_t now = 0;  // 由外部提供时间戳, 这里简化
    // 实际项目中使用 HAL_GetTick()
    _gait.phaseProgress = 0.5f;  // 简化: 实际根据角度/时间线性插值

    return _gait;
}

void GaitDetector::_transitionTo(GaitPhase newPhase) {
    _gait.phase = newPhase;
    _gait.phaseProgress = 0.0f;
    // _phaseEnterTime = HAL_GetTick();
}

void GaitDetector::reset() {
    _gait = {};
    _gait.isLeftLeg = _isLeft;
    memset(_angleWindow, 0, sizeof(_angleWindow));
    memset(_velWindow, 0, sizeof(_velWindow));
    _windowIdx = 0;
    _smoothAngle = _smoothVel = 0;
    _fsrActive = false;
}
