#include "pid_controller.h"
#include <math.h>

PIDController::PIDController(float kp, float ki, float kd, float dt)
    : _kp(kp), _ki(ki), _kd(kd), _dt(dt)
    , _outMin(-1.0f), _outMax(1.0f), _integralMax(1.0f)
    , _deadband(0.0f)
    , _integral(0), _prevError(0), _prevMeasurement(0)
    , _pTerm(0), _iTerm(0), _dTerm(0), _output(0)
    , _outputBias(0), _firstRun(true)
{}

void PIDController::setGains(float kp, float ki, float kd) {
    _kp = kp; _ki = ki; _kd = kd;
}

void PIDController::setLimits(float outMin, float outMax, float integralMax) {
    _outMin = outMin;
    _outMax = outMax;
    _integralMax = integralMax;
}

float PIDController::update(float setpoint, float measurement) {
    return update(setpoint - measurement);
}

float PIDController::update(float error) {
    if (_firstRun) {
        _prevError = error;
        _firstRun = false;
    }

    // Deadband
    if (fabsf(error) < _deadband) {
        error = 0;
    }

    // P term
    _pTerm = _kp * error;

    // I term with anti-windup (clamping)
    _integral += _ki * error * _dt;
    if (_integral >  _integralMax) _integral =  _integralMax;
    if (_integral < -_integralMax) _integral = -_integralMax;
    _iTerm = _integral;

    // D term (derivative on measurement to avoid kick)
    _dTerm = _kd * (error - _prevError) / _dt;
    _prevError = error;

    // Sum + bias
    _output = _pTerm + _iTerm + _dTerm + _outputBias;

    // Output clamp
    if (_output > _outMax) {
        _output = _outMax;
        // 条件积分反算: 如果输出饱和且误差同向, 则冻结积分
        if (_ki > 0 && error * _ki > 0) {
            _integral -= _ki * error * _dt;
        }
    }
    if (_output < _outMin) {
        _output = _outMin;
        if (_ki > 0 && error * _ki > 0) {
            _integral -= _ki * error * _dt;
        }
    }

    return _output;
}

void PIDController::reset() {
    _integral = 0;
    _prevError = 0;
    _prevMeasurement = 0;
    _pTerm = _iTerm = _dTerm = _output = 0;
    _firstRun = true;
}
