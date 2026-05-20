#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include "pico/stdlib.h"
#include "pico/time.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Servo {
    unsigned int gpio;
    unsigned int period_usec;
    unsigned int duty_min_usec;
    unsigned int duty_max_usec;
    float start_deg;
    float sec_per_60;
    float max_degrees;

    float current_deg;
    unsigned int _pwm_slice;
    unsigned int _pwm_channel;
} Servo;

void servo_init(Servo *servo);
void servo_deinit(Servo *servo);

void servo_set_rad(Servo *servo, float target_rad);
void servo_set_deg(Servo *servo, float target_deg);
void servo_set_rad_wait(Servo *servo, float target_rad);
void servo_set_deg_wait(Servo *servo, float target_deg);

float servo_get_rad(Servo *servo);
float servo_get_deg(Servo *servo);

#ifdef __cplusplus
}
#endif

#endif
