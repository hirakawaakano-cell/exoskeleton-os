/**
 * 通用 PID 控制器
 *
 * 支持位置/速度/力矩三种模式，带抗积分饱和和限幅
 */

#ifndef EXO_PID_CONTROLLER_H
#define EXO_PID_CONTROLLER_H

#include <stdint.h>

class PIDController {
public:
    PIDController(float kp = 0, float ki = 0, float kd = 0,
                  float dt = 0.001f);

    void setGains(float kp, float ki, float kd);
    void setDt(float dt) { _dt = dt; }
    void setLimits(float outMin, float outMax, float integralMax);
    void setDeadband(float db) { _deadband = db; }

    float update(float setpoint, float measurement);
    float update(float error);
    void  reset();
    void  setOutputBias(float bias) { _outputBias = bias; }

    float getP() const { return _pTerm; }
    float getI() const { return _iTerm; }
    float getD() const { return _dTerm; }
    float getOutput() const { return _output; }

private:
    float _kp, _ki, _kd;
    float _dt;
    float _outMin, _outMax;
    float _integralMax;
    float _deadband;

    float _integral;
    float _prevError;
    float _prevMeasurement;
    float _pTerm, _iTerm, _dTerm;
    float _output;
    float _outputBias;
    bool  _firstRun;
};

#endif
