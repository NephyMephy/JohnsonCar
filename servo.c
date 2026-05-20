#include "servo.h"

#include <math.h>
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#ifndef TO_RAD
#define TO_RAD(degrees) ((degrees) * (float)M_PI / 180.0f)
#endif

#ifndef TO_DEG
#define TO_DEG(radians) ((radians) * 180.0f / (float)M_PI)
#endif

#define CLKDIV 100.0f
#define MICRO_PER_SEC 1000000u

static uint32_t sys_hz;

static float clamp_deg(const Servo *servo, float deg) {
    if (deg < 0.0f) {
        return 0.0f;
    }
    if (deg > servo->max_degrees) {
        return servo->max_degrees;
    }
    return deg;
}

static unsigned int deg_to_duty_usec(const Servo *servo, float deg) {
    float ratio = clamp_deg(servo, deg) / servo->max_degrees;
    return (unsigned int)(servo->duty_min_usec + ratio * (servo->duty_max_usec - servo->duty_min_usec));
}

static void set_deg_internal(Servo *servo, float target_deg) {
    target_deg = clamp_deg(servo, target_deg);
    unsigned int duty_usec = deg_to_duty_usec(servo, target_deg);
    unsigned int duty_val = (unsigned int)((sys_hz / CLKDIV) * duty_usec / MICRO_PER_SEC);
    pwm_set_chan_level(servo->_pwm_slice, servo->_pwm_channel, duty_val);
    servo->current_deg = target_deg;
}

void servo_init(Servo *servo) {
    gpio_set_function(servo->gpio, GPIO_FUNC_PWM);

    servo->_pwm_slice = pwm_gpio_to_slice_num(servo->gpio);
    servo->_pwm_channel = pwm_gpio_to_channel(servo->gpio);

    if (!servo->period_usec) {
        servo->period_usec = 20000u;
    }
    if (!servo->duty_min_usec) {
        servo->duty_min_usec = 500u;
    }
    if (!servo->duty_max_usec) {
        servo->duty_max_usec = 2500u;
    }
    if (!servo->sec_per_60) {
        servo->sec_per_60 = 0.5f;
    }
    if (!servo->max_degrees) {
        servo->max_degrees = 180.0f;
    }

    sys_hz = clock_get_hz(clk_sys);
    pwm_set_clkdiv(servo->_pwm_slice, CLKDIV);
    unsigned int wrap_val = (unsigned int)(((float)sys_hz / CLKDIV) * (float)servo->period_usec / (float)MICRO_PER_SEC);
    pwm_set_wrap(servo->_pwm_slice, wrap_val);

    servo->current_deg = 0.0f;
    set_deg_internal(servo, servo->start_deg);
    pwm_set_enabled(servo->_pwm_slice, true);
}

void servo_deinit(Servo *servo) {
    pwm_set_enabled(servo->_pwm_slice, false);
    gpio_set_function(servo->gpio, GPIO_FUNC_NULL);
    gpio_set_dir(servo->gpio, GPIO_IN);
    servo->current_deg = 0.0f;
}

void servo_set_rad(Servo *servo, float target_rad) {
    set_deg_internal(servo, TO_DEG(target_rad));
}

void servo_set_deg(Servo *servo, float target_deg) {
    set_deg_internal(servo, target_deg);
}

void servo_set_rad_wait(Servo *servo, float target_rad) {
    float target_deg = TO_DEG(target_rad);
    float delta_deg = fabsf(target_deg - servo->current_deg);
    unsigned int wait_ms = (unsigned int)(delta_deg / 60.0f * servo->sec_per_60 * 1000.0f);
    servo_set_rad(servo, target_rad);
    sleep_ms(wait_ms);
}

void servo_set_deg_wait(Servo *servo, float target_deg) {
    servo_set_rad_wait(servo, TO_RAD(target_deg));
}

float servo_get_rad(Servo *servo) {
    return TO_RAD(servo->current_deg);
}

float servo_get_deg(Servo *servo) {
    return servo->current_deg;
}
