#include "admittance_control.h"
#include <algorithm>

AdmittanceControl::AdmittanceControl()
    : _mass(ADMITTANCE_MASS_KG)
    , _damping(ADMITTANCE_DAMPING)
    , _stiffness(ADMITTANCE_STIFFNESS)
    , _maxDelta(ADMITTANCE_MAX_DELTA_RAD)
    , _position(0), _velocity(0)
{}

void AdmittanceControl::setParameters(float mass, float damping, float stiffness) {
    _mass = mass;
    _damping = damping;
    _stiffness = stiffness;
}

float AdmittanceControl::update(float interactionForce, float dt) {
    if (dt < 0.0001f || dt > 0.1f) return 0;

    // 二阶导纳模型: 加速度 = (F - B·速度 - K·位置) / M
    float accel = (interactionForce - _damping * _velocity
                   - _stiffness * _position) / _mass;

    // 欧拉积分
    _velocity += accel * dt;
    _position += _velocity * dt;

    // 限幅
    if (_velocity > 8.0f)  _velocity = 8.0f;
    if (_velocity < -8.0f) _velocity = -8.0f;

    float clampedPos = std::clamp(_position, -_maxDelta, _maxDelta);
    if (clampedPos != _position) {
        _position = clampedPos;
        _velocity = 0;
    }

    return _position;
}

void AdmittanceControl::reset() {
    _position = 0;
    _velocity = 0;
}
