#include "uart_protocol.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern "C" {
    extern void uart_send_byte(uint8_t b);
    extern void uart_send_buf(const uint8_t* buf, uint16_t len);
    extern int  uart_read_byte();
    extern int  uart_available();
}

void UARTProtocol::begin(uint32_t baudrate) {
    (void)baudrate;
    printf("\r\n=== Exoskeleton-OS v1.0 ===\r\n");
    printf("Node: %s\r\n", JOINT_NAME);
}

void UARTProtocol::printf(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    _sendBuffer((const uint8_t*)buf, len > 0 ? len : 0);
}

void UARTProtocol::sendTelemetry(float angle, float velocity, float torque,
                                  float current, float temp, float voltage,
                                  uint8_t mode, uint8_t gait) {
    printf("TEL,%s,%.3f,%.3f,%.3f,%.2f,%.1f,%.1f,%d,%d\r\n",
           JOINT_NAME, angle, velocity, torque, current, temp, voltage, mode, gait);
}

void UARTProtocol::sendJSON(const char* json) {
    _sendBuffer((const uint8_t*)json, strlen(json));
}

bool UARTProtocol::pollCommand(char* cmd, uint16_t maxLen) {
    if (!uart_available()) return false;
    uint16_t i = 0;
    while (uart_available() && i < maxLen - 1) {
        int c = uart_read_byte();
        if (c < 0) break;
        if (c == '\r' || c == '\n') {
            cmd[i] = 0;
            return i > 0;
        }
        cmd[i++] = (char)c;
    }
    cmd[i] = 0;
    return false;
}

void UARTProtocol::printHelp() {
    printf("\r\n--- Commands ---\r\n");
    printf("e [0|1]      : enable/disable motor\r\n");
    printf("t <Nm>       : set torque (Nm)\r\n");
    printf("p <rad>      : set position (rad)\r\n");
    printf("m <0-11>     : set mode\r\n");
    printf("pid <p> <i> <d> <loop>  : set PID gains\r\n");
    printf("adm <m> <d> <k>         : set admittance\r\n");
    printf("g            : get status\r\n");
    printf("s            : start streaming telemetry\r\n");
    printf("x            : stop\r\n");
    printf("?            : help\r\n");
}

void UARTProtocol::_sendByte(uint8_t b) {
    uart_send_byte(b);
}

void UARTProtocol::_sendBuffer(const uint8_t* buf, uint16_t len) {
    uart_send_buf(buf, len);
}
