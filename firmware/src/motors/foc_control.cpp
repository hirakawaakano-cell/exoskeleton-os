#include "foc_control.h"
#include <math.h>
#include <algorithm>

FOCControl::FOCControl()
    : _maxCurrent(20.0f)
{
    _pidD = PIDController(2.0f, 0.05f, 0.0f, 0.0001f);  // dt=0.1ms (10kHz)
    _pidQ = PIDController(2.0f, 0.05f, 0.0f, 0.0001f);
    _pidD.setLimits(-1.0f, 1.0f, 0.5f);
    _pidQ.setLimits(-1.0f, 1.0f, 0.5f);
    _state = {};
}

void FOCControl::setGains(float kp, float ki) {
    _pidD.setGains(kp, ki, 0);
    _pidQ.setGains(kp, ki, 0);
}

FOCState& FOCControl::step(float ia, float ib, float ic,
                            float elecAngle, float busVoltage,
                            float iqRef, float idRef) {
    if (busVoltage < 1.0f) busVoltage = 48.0f;  // 保护

    _state.ia = ia; _state.ib = ib; _state.ic = ic;
    _state.electrical_angle = elecAngle;
    _state.bus_voltage = busVoltage;
    _state.i_q_ref = iqRef;
    _state.i_d_ref = idRef;

    // 电流限幅
    if (iqRef >  _maxCurrent) iqRef =  _maxCurrent;
    if (iqRef < -_maxCurrent) iqRef = -_maxCurrent;

    // 1. Clark 变换 (abc → αβ)
    clarkTransform(ia, ib, ic, _state.i_alpha, _state.i_beta);

    // 2. Park 变换 (αβ → dq)
    parkTransform(_state.i_alpha, _state.i_beta, elecAngle,
                  _state.i_d, _state.i_q);

    // 3. dq 轴 PI 控制
    _state.v_d = _pidD.update(idRef, _state.i_d);
    _state.v_q = _pidQ.update(iqRef, _state.i_q);

    // 4. 逆 Park 变换 (dq → αβ)
    invParkTransform(_state.v_d, _state.v_q, elecAngle,
                     _state.v_alpha, _state.v_beta);

    // 5. SVPWM (αβ → 三相占空比)
    svpwm(_state.v_alpha, _state.v_beta, busVoltage,
          _state.duty_a, _state.duty_b, _state.duty_c);

    return _state;
}

void FOCControl::clarkTransform(float ia, float ib, float ic,
                                 float& iAlpha, float& iBeta) {
    iAlpha = ia;
    iBeta  = (ia + 2.0f * ib) * 0.577350269f;  // 1/√3
}

void FOCControl::parkTransform(float iAlpha, float iBeta, float angle,
                                float& iD, float& iQ) {
    float s = sinf(angle);
    float c = cosf(angle);
    iD =  iAlpha * c + iBeta * s;
    iQ = -iAlpha * s + iBeta * c;
}

void FOCControl::invParkTransform(float vD, float vQ, float angle,
                                   float& vAlpha, float& vBeta) {
    float s = sinf(angle);
    float c = cosf(angle);
    vAlpha = vD * c - vQ * s;
    vBeta  = vD * s + vQ * c;
}

void FOCControl::svpwm(float vAlpha, float vBeta, float vBus,
                        float& dutyA, float& dutyB, float& dutyC) {
    // 限制调制比 (不进入过调制区)
    float modMax = vBus * 0.57735f;  // Vbus / √3
    if (vAlpha >  modMax) vAlpha =  modMax;
    if (vAlpha < -modMax) vAlpha = -modMax;
    if (vBeta  >  modMax) vBeta  =  modMax;
    if (vBeta  < -modMax) vBeta  = -modMax;

    // 逆 Clark → 三相电压
    float va = vAlpha;
    float vb = -0.5f * vAlpha + 0.866025f * vBeta;  // √3/2
    float vc = -0.5f * vAlpha - 0.866025f * vBeta;

    // 三次谐波注入 (提升15%电压利用率)
    float vMin = std::min({va, vb, vc});
    float vMax = std::max({va, vb, vc});
    float vOffset = (vMax + vMin) * 0.5f;

    va -= vOffset; vb -= vOffset; vc -= vOffset;

    // 归一化为占空比 [0, 1]
    float halfBus = vBus * 0.5f;

    dutyA = std::clamp((va / halfBus + 1.0f) * 0.5f, 0.02f, 0.98f);
    dutyB = std::clamp((vb / halfBus + 1.0f) * 0.5f, 0.02f, 0.98f);
    dutyC = std::clamp((vc / halfBus + 1.0f) * 0.5f, 0.02f, 0.98f);
}
