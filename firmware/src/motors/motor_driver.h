/**
 * BLDC 电机驱动抽象层
 *
 * 封装 PWM 输出、电流采样、使能控制
 */

#ifndef EXO_MOTOR_DRIVER_H
#define EXO_MOTOR_DRIVER_H

#include <stdint.h>
#include "foc_control.h"

class MotorDriver {
public:
    bool begin();
    void enable();
    void disable();
    bool isEnabled() const { return _enabled; }

    // 电流采样 (由 ADC 中断触发)
    void sampleCurrents(float& ia, float& ib, float& ic,
                        float& busVoltage);
    float sampleTemperature();

    // PWM 输出
    void setPWM(float dutyA, float dutyB, float dutyC);

    // 高级控制接口
    void setTorque(float torqueNm, float ktNmPerAmp, float elecAngle,
                   float busVoltage);
    void brake();

    // 校准 (首次上电时执行)
    void calibrateEncoder(float& offset);

private:
    bool    _enabled = false;
    float   _currentOffsetA = 0, _currentOffsetB = 0, _currentOffsetC = 0;
    FOCControl _foc;
};

#endif
