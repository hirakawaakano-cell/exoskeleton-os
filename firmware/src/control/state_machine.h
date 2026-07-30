/**
 * 系统安全状态机
 *
 * 管理整个外骨骼系统的运行模式和故障保护
 */

#ifndef EXO_STATE_MACHINE_H
#define EXO_STATE_MACHINE_H

#include <stdint.h>
#include "config.h"

struct SystemState {
    SystemMode mode;
    uint32_t   uptimeMs;
    uint32_t   faultCode;
    float      batteryVoltage;
    float      batteryPercent;
    float      cpuTemp;
    uint8_t    activeJointCount;
    bool       emergencyStop;
};

class StateMachine {
public:
    StateMachine();

    SystemMode getMode() const { return _state.mode; }
    const SystemState& getState() const { return _state; }

    SystemMode transition(SystemMode newMode);
    void        checkFaults(float busVoltage, float motorTemp,
                            bool canTimeout, bool imuFault);
    void        tick(uint32_t nowMs);

    void setEmergencyStop(bool active);
    bool isFaulted() const { return _state.mode == MODE_FAULT
                                  || _state.mode == MODE_EMERGENCY; }

private:
    void _setFault(uint32_t code);
    bool _canTransitionTo(SystemMode target);

    SystemState _state;
    uint32_t    _lastHeartbeat;
};

#endif
