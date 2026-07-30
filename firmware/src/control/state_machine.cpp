#include "state_machine.h"

StateMachine::StateMachine() {
    _state = {};
    _state.mode = MODE_INIT;
    _lastHeartbeat = 0;
}

SystemMode StateMachine::transition(SystemMode newMode) {
    if (_state.mode == MODE_EMERGENCY && newMode != MODE_INIT) {
        return _state.mode;  // 急停后只能复位
    }

    if (_canTransitionTo(newMode)) {
        _state.mode = newMode;
        _state.faultCode = 0;
    }
    return _state.mode;
}

bool StateMachine::_canTransitionTo(SystemMode target) {
    SystemMode cur = _state.mode;
    if (cur == target) return true;

    // INIT 可以转到任何模式（自检完成）
    if (cur == MODE_INIT) return true;

    // 任何模式可以转到 FAULT/EMERGENCY
    if (target == MODE_FAULT || target == MODE_EMERGENCY) return true;

    // FAULT 只能通过 INIT 恢复 (需要重启)
    if (cur == MODE_FAULT && target == MODE_INIT) return true;

    // IDLE ↔ STANDBY ↔ 各种运动模式
    switch (cur) {
        case MODE_IDLE:
            return target == MODE_STANDBY || target == MODE_INIT;
        case MODE_STANDBY:
            return target == MODE_IDLE
                || target == MODE_WALK
                || target == MODE_RUN
                || target == MODE_STAIR_UP
                || target == MODE_STAIR_DOWN
                || target == MODE_SQUAT
                || target == MODE_STAND
                || target == MODE_CUSTOM;
        case MODE_WALK:
        case MODE_RUN:
        case MODE_STAIR_UP:
        case MODE_STAIR_DOWN:
        case MODE_SQUAT:
        case MODE_STAND:
        case MODE_CUSTOM:
            return target == MODE_STANDBY || target == MODE_IDLE;
        default:
            return false;
    }
}

void StateMachine::checkFaults(float busVoltage, float motorTemp,
                                bool canTimeout, bool imuFault) {
    if (_state.mode == MODE_EMERGENCY) return;
    if (_state.mode == MODE_INIT) return;

    // 急停按钮
    if (_state.emergencyStop) {
        _setFault(0x0001);
        return;
    }

    // 欠压
    if (busVoltage < 36.0f) {
        _setFault(0x0010);
        return;
    }

    // 过热
    if (motorTemp > SAFETY_OVERTEMP_C) {
        _setFault(0x0020);
        return;
    }

    // CAN 超时 (仅非主控节点)
    if (canTimeout) {
        _setFault(0x0040);
        return;
    }

    // IMU 故障
    if (imuFault) {
        _setFault(0x0080);
        return;
    }
}

void StateMachine::_setFault(uint32_t code) {
    _state.faultCode = code;
    _state.mode = MODE_FAULT;
}

void StateMachine::setEmergencyStop(bool active) {
    _state.emergencyStop = active;
    if (active) {
        _state.mode = MODE_EMERGENCY;
        _state.faultCode = 0xFFFF;
    }
}

void StateMachine::tick(uint32_t nowMs) {
    _state.uptimeMs = nowMs;
}
