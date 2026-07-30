#include "motor_driver.h"
#include "config.h"

extern "C" {
    extern void pwm_set_duty(uint8_t channel, float duty);
    extern float adc_read_voltage(uint8_t channel);
    extern void gpio_write(uint16_t pin, bool state);
    extern uint32_t micros(void);
}

// INA240: 增益20V/V, 采样电阻 0.003Ω, 零电流电压 = Vref/2
static constexpr float SHUNT_RESISTANCE = 0.003f;
static constexpr float INA_GAIN          = 20.0f;
static constexpr float INA_VREF          = 1.65f;  // 3.3V/2
static constexpr float CURRENT_SCALE     = 1.0f / (SHUNT_RESISTANCE * INA_GAIN);

bool MotorDriver::begin() {
    // 校准 ADC 零点
    constexpr int calSamples = 200;
    float sumA = 0, sumB = 0, sumC = 0;
    for (int i = 0; i < calSamples; i++) {
        sumA += adc_read_voltage(0);
        sumB += adc_read_voltage(1);
        sumC += adc_read_voltage(2);
    }
    _currentOffsetA = sumA / calSamples;
    _currentOffsetB = sumB / calSamples;
    _currentOffsetC = sumC / calSamples;

    _foc.setCurrentLimits(CURRENT_LIMIT_A);
    _foc.setGains(PID_CUR_P, PID_CUR_I);

    return true;
}

void MotorDriver::enable() {
    gpio_write(PIN_EN_GATE, true);
    _enabled = true;
}

void MotorDriver::disable() {
    setPWM(0, 0, 0);
    gpio_write(PIN_EN_GATE, false);
    _enabled = false;
}

void MotorDriver::sampleCurrents(float& ia, float& ib, float& ic,
                                  float& busVoltage) {
    float vA = adc_read_voltage(0);
    float vB = adc_read_voltage(1);
    float vC = adc_read_voltage(2);
    busVoltage = adc_read_voltage(3);

    ia = (vA - _currentOffsetA) * CURRENT_SCALE;
    ib = (vB - _currentOffsetB) * CURRENT_SCALE;
    ic = (vC - _currentOffsetC) * CURRENT_SCALE;
}

float MotorDriver::sampleTemperature() {
    float v = adc_read_voltage(5);
    float r = (3.3f - v) / v * 10000.0f;  // 分压电阻 10k
    float temp = 1.0f / (1.0f/298.15f + logf(r/10000.0f)/3950.0f) - 273.15f;
    return temp;
}

void MotorDriver::setPWM(float dutyA, float dutyB, float dutyC) {
    if (!_enabled) return;
    pwm_set_duty(0, dutyA);
    pwm_set_duty(1, dutyB);
    pwm_set_duty(2, dutyC);
}

void MotorDriver::setTorque(float torqueNm, float ktNmPerAmp,
                             float elecAngle, float busVoltage) {
    if (!_enabled) { setPWM(0,0,0); return; }

    float iqRef = torqueNm / ktNmPerAmp;

    float ia, ib, ic, vBus;
    sampleCurrents(ia, ib, ic, vBus);

    FOCState& s = _foc.step(ia, ib, ic, elecAngle, busVoltage, iqRef, 0);
    setPWM(s.duty_a, s.duty_b, s.duty_c);
}

void MotorDriver::brake() {
    setPWM(0.5f, 0.5f, 0.5f);  // 三相下桥全开 = 短路制动
}
