/**
 * 串口调试/监控协议
 *
 * 用于开发阶段的参数调优和数据可视化
 */

#ifndef EXO_UART_PROTOCOL_H
#define EXO_UART_PROTOCOL_H

#include <stdint.h>

class UARTProtocol {
public:
    void begin(uint32_t baudrate = 921600);

    void printf(const char* fmt, ...);

    void sendTelemetry(float angle, float velocity, float torque,
                       float current, float temp, float voltage,
                       uint8_t mode, uint8_t gait);

    void sendJSON(const char* json);

    bool pollCommand(char* cmd, uint16_t maxLen);

    void printHelp();

private:
    void _sendByte(uint8_t b);
    void _sendBuffer(const uint8_t* buf, uint16_t len);
};

#endif
