#include "pwm_servo.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#define SERVO_PERIOD_US 20000  // 50 Hz

void PwmServo::attach(int pin, int min_us, int max_us){
    m_pin = pin;
    m_min_us = min_us;
    m_max_us = max_us;

    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);

    // Divide the system clock down to 1 MHz so one PWM count = 1 us
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, clock_get_hz(clk_sys) / 1000000.0f);
    pwm_config_set_wrap(&cfg, SERVO_PERIOD_US - 1);

    // No pulses until the first writeMicroseconds(), so the servo doesn't jump on attach
    pwm_set_gpio_level(pin, 0);
    pwm_init(slice, &cfg, true);
}

void PwmServo::writeMicroseconds(int us){
    if(m_pin < 0) return;
    us = constrain(us, m_min_us, m_max_us);
    pwm_set_gpio_level(m_pin, us);
}
