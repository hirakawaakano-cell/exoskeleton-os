/**
 * 导纳控制 (Admittance Control)
 *
 * 将人机交互力映射为关节角度修正量
 * 模型: F_ext = M·ẍ + B·ẋ + K·x
 */

#ifndef EXO_ADMITTANCE_CONTROL_H
#define EXO_ADMITTANCE_CONTROL_H

#include "config.h"

class AdmittanceControl {
public:
    AdmittanceControl();

    void setParameters(float mass, float damping, float stiffness);
    void setMaxDelta(float maxDeltaRad) { _maxDelta = maxDeltaRad; }

    float update(float interactionForce, float dt);
    void  reset();

    float getPositionOffset()  const { return _position; }
    float getVelocityOffset()  const { return _velocity; }

private:
    float _mass, _damping, _stiffness;
    float _maxDelta;
    float _position, _velocity;
};

#endif
