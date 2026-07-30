/**
 * FOC (Field-Oriented Control) 磁场定向控制
 *
 * 包含: Clark变换 → Park变换 → dq轴PI控制 → 逆Park → SVPWM
 * 电流环以 10kHz 运行
 */

#ifndef EXO_FOC_CONTROL_H
#define EXO_FOC_CONTROL_H

#include "pid_controller.h"

struct FOCState {
    float ia, ib, ic;        // 相电流 (A)
    float i_alpha, i_beta;   // α-β 轴电流
    float i_d, i_q;          // d-q 轴电流
    float i_d_ref, i_q_ref;  // d-q 参考电流
    float v_d, v_q;          // d-q 输出电压
    float v_alpha, v_beta;   // α-β 输出电压
    float electrical_angle;  // 电角度 (rad)
    float duty_a, duty_b, duty_c; // PWM占空比 [0, 1]
    float bus_voltage;        // 母线电压 (V)
};

class FOCControl {
public:
    FOCControl();

    void setCurrentLimits(float maxCurrent) { _maxCurrent = maxCurrent; }
    void setGains(float kp, float ki);

    FOCState& step(float ia, float ib, float ic,
                   float elecAngle, float busVoltage,
                   float iqRef = 0, float idRef = 0);

    const FOCState& getState() const { return _state; }

private:
    void clarkTransform(float ia, float ib, float ic,
                        float& iAlpha, float& iBeta);
    void parkTransform(float iAlpha, float iBeta, float angle,
                       float& iD, float& iQ);
    void invParkTransform(float vD, float vQ, float angle,
                          float& vAlpha, float& vBeta);
    void svpwm(float vAlpha, float vBeta, float vBus,
               float& dutyA, float& dutyB, float& dutyC);

    FOCState      _state;
    PIDController _pidD;
    PIDController _pidQ;
    float         _maxCurrent;
};

#endif
