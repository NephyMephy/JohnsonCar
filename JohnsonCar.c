#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "hardware/pwm.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "servo.h"

// ── Pin Definitions ──
#define ESC_PIN         0   // GP0 - Motor ESC PWM signal
#define SERVO_PIN       21  // GP21 - Metal Gear 9g Micro Servo (MG90S) PWM signal

#define TCS_SDA_PIN     10  // GP10 - I2C SDA
#define TCS_SCL_PIN     11  // GP11 - I2C SCL
#define TCS_INT_PIN     12  // GP12 - TCS34725 interrupt
#define TCS_LED_PIN     13  // GP13 - TCS34725 LED

// ── I2C Configjkk ──
#define TCS_I2C         i2c1
#define TCS_I2C_FREQ    400000  // 400 kHz

// ── TCS34725 Registers ──
#define TCS34725_ADDR           0x29
#define TCS34725_COMMAND_BIT    0x80
#define TCS34725_ENABLE         0x00
#define TCS34725_ATIME          0x01
#define TCS34725_CONTROL        0x0F
#define TCS34725_ID             0x12
#define TCS34725_CDATAL         0x14
#define TCS34725_RDATAL         0x16
#define TCS34725_GDATAL         0x18
#define TCS34725_BDATAL         0x1A

#define TCS34725_ENABLE_PON     0x01
#define TCS34725_ENABLE_AEN     0x02

// ── ESC PWM Config ──
// Brushed car ESC: 50 Hz (20 ms period)
// 1000 us = full reverse/brake, 1500 us = neutral, 2000 us = typical full forward
#define ESC_PWM_FREQ    50
#define ESC_WRAP        24999   // wrap value for 50 Hz PWM
#define ESC_NEUTRAL_US  1500    // 1.5 ms pulse = neutral / arm position
#define ESC_MIN_US      1000    // 1.0 ms pulse = full reverse/brake
#define ESC_MAX_US      2500    // 3.0 ms pulse = extended forward test range

// ── Metal Gear 9g Micro Servo (MG90S) Config ──
#define SERVO_DEFAULT_MIN_US 1000
#define SERVO_DEFAULT_MAX_US 2000
#define SERVO_DEFAULT_ANGLE_DEG 90

#define COLOR_PWM_LOW_US     1700
#define COLOR_PWM_MEDIUM_US  2000
#define COLOR_PWM_HIGH_US    1500

static uint esc_slice;
static uint esc_channel;
static Servo servo_motor = {
    .gpio = SERVO_PIN,
    .period_usec = 20000u,
    .duty_min_usec = SERVO_DEFAULT_MIN_US,
    .duty_max_usec = SERVO_DEFAULT_MAX_US,
    .start_deg = SERVO_DEFAULT_ANGLE_DEG,
    .sec_per_60 = 0.5f,
    .max_degrees = 180.0f,
};
static float servo_default_deg = SERVO_DEFAULT_ANGLE_DEG;

typedef struct {
    uint16_t r_min;
    uint16_t r_max;
    uint16_t g_min;
    uint16_t g_max;
    uint16_t b_min;
    uint16_t b_max;
    uint16_t c_min;
    uint16_t c_max;
    uint16_t pwm_us;
    const char *label;
} color_pwm_range_t;

static const color_pwm_range_t color_pwm_ranges[] = {
    // Wide approximate min-max from Green.csv, Red.csv, and Neutral.csv.
    {263, 326, 358, 426, 267, 340, 875, 1135, COLOR_PWM_LOW_US, "green"},
    {360, 414, 319, 374, 266, 316, 932, 1108, COLOR_PWM_MEDIUM_US, "red"},
    {1350, 1441, 1221, 1326, 847, 943, 3352, 3741, COLOR_PWM_HIGH_US, "neutral"}
};

// Convert microseconds pulse width to PWM level
static uint16_t us_to_level(uint32_t us) {
    // period = 20000 us, wrap = ESC_WRAP
    return (uint16_t)((uint32_t)us * (ESC_WRAP + 1) / 20000);
}

static void esc_init(void) {
    gpio_set_function(ESC_PIN, GPIO_FUNC_PWM);
    esc_slice = pwm_gpio_to_slice_num(ESC_PIN);
    esc_channel = pwm_gpio_to_channel(ESC_PIN);

    // Compute clock divider from actual system clock for exact 50 Hz PWM
    // div = sys_clk / (ESC_PWM_FREQ * (ESC_WRAP + 1))
    float clk_div = (float)clock_get_hz(clk_sys) / (ESC_PWM_FREQ * (ESC_WRAP + 1));

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, clk_div);
    pwm_config_set_wrap(&cfg, ESC_WRAP);
    pwm_init(esc_slice, &cfg, true);

    // Start at neutral (arm the ESC)
    pwm_set_chan_level(esc_slice, esc_channel, us_to_level(ESC_NEUTRAL_US));
}

static void esc_set_us(uint32_t us) {
    if (us < ESC_MIN_US) us = ESC_MIN_US;
    if (us > ESC_MAX_US) us = ESC_MAX_US;
    pwm_set_chan_level(esc_slice, esc_channel, us_to_level(us));
}

static void servo_setup(void) {
    servo_motor.start_deg = servo_default_deg;
    servo_init(&servo_motor);
}

static uint32_t servo_deg_to_us(float deg) {
    if (deg < 0.0f) {
        deg = 0.0f;
    }
    if (deg > servo_motor.max_degrees) {
        deg = servo_motor.max_degrees;
    }

    float ratio = deg / servo_motor.max_degrees;
    return (uint32_t)(servo_motor.duty_min_usec + ratio * (servo_motor.duty_max_usec - servo_motor.duty_min_usec));
}

static uint16_t servo_us_to_level(uint32_t pulse_us) {
    const float clkdiv = 100.0f;
    uint32_t sys_hz = clock_get_hz(clk_sys);
    return (uint16_t)(((float)sys_hz / clkdiv) * (float)pulse_us / 1000000.0f);
}

static void servo_set_raw_us(uint32_t pulse_us) {
    if (pulse_us < servo_motor.duty_min_usec) {
        pulse_us = servo_motor.duty_min_usec;
    }
    if (pulse_us > servo_motor.duty_max_usec) {
        pulse_us = servo_motor.duty_max_usec;
    }
    pwm_set_chan_level(servo_motor._pwm_slice, servo_motor._pwm_channel, servo_us_to_level(pulse_us));
}

static void servo_set_neutral(void) {
    servo_set_deg(&servo_motor, SERVO_DEFAULT_ANGLE_DEG);
}

static void servo_raw_timed(uint32_t pulse_us, uint32_t duration_ms) {
    servo_set_raw_us(pulse_us);
    printf("Servo raw pulse %lu us for %lu ms\n", (unsigned long)pulse_us, (unsigned long)duration_ms);
    sleep_ms(duration_ms);
    servo_set_neutral();
    printf("Servo returned to neutral (%.0f deg, %lu us)\n",
           servo_get_deg(&servo_motor),
           (unsigned long)servo_deg_to_us(servo_get_deg(&servo_motor)));
}

static void servo_test(void) {
    static const float test_positions[] = {0.0f, 30.0f, 45.0f, 60.0f, 90.0f, 120.0f, 135.0f, 150.0f, 180.0f, 90.0f};

    printf("Servo test on GP%d: sweeping positions...\n", SERVO_PIN);
    for (size_t i = 0; i < sizeof(test_positions) / sizeof(test_positions[0]); ++i) {
        float angle = test_positions[i];
        servo_set_deg(&servo_motor, angle);
        printf("Servo -> %.0f deg (%lu us)\n", servo_get_deg(&servo_motor), (unsigned long)servo_deg_to_us(servo_get_deg(&servo_motor)));
        sleep_ms(750);
        if (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
            printf("Servo test cancelled.\n");
            return;
        }
    }
    printf("Servo test complete.\n");
}

// ── TCS34725 I2C helpers ──

static int tcs_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { TCS34725_COMMAND_BIT | reg, val };
    return i2c_write_blocking(TCS_I2C, TCS34725_ADDR, buf, 2, false);
}

static int tcs_read_reg(uint8_t reg, uint8_t *val) {
    uint8_t cmd = TCS34725_COMMAND_BIT | reg;
    int ret = i2c_write_blocking(TCS_I2C, TCS34725_ADDR, &cmd, 1, true);
    if (ret < 0) return ret;
    return i2c_read_blocking(TCS_I2C, TCS34725_ADDR, val, 1, false);
}

static int tcs_read16(uint8_t reg, uint16_t *val) {
    uint8_t buf[2];
    uint8_t cmd = TCS34725_COMMAND_BIT | reg;
    int ret = i2c_write_blocking(TCS_I2C, TCS34725_ADDR, &cmd, 1, true);
    if (ret < 0) return ret;
    ret = i2c_read_blocking(TCS_I2C, TCS34725_ADDR, buf, 2, false);
    if (ret < 0) return ret;
    *val = (uint16_t)(buf[1] << 8 | buf[0]);
    return 0;
}

static bool tcs_init(void) {
    // Setup I2C pins
    i2c_init(TCS_I2C, TCS_I2C_FREQ);
    gpio_set_function(TCS_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(TCS_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(TCS_SDA_PIN);
    gpio_pull_up(TCS_SCL_PIN);

    // LED pin
    gpio_init(TCS_LED_PIN);
    gpio_set_dir(TCS_LED_PIN, GPIO_OUT);
    gpio_put(TCS_LED_PIN, 1); // LED on by default

    // INT pin (active low, optional)
    gpio_init(TCS_INT_PIN);
    gpio_set_dir(TCS_INT_PIN, GPIO_IN);
    gpio_pull_up(TCS_INT_PIN);

    sleep_ms(10);

    // Check sensor ID
    uint8_t id = 0;
    if (tcs_read_reg(TCS34725_ID, &id) < 0) {
        printf("TCS34725: I2C read failed\n");
        return false;
    }
    // TCS34725 ID should be 0x44 or 0x4D
    if (id != 0x44 && id != 0x4D) {
        printf("TCS34725: unexpected ID 0x%02X\n", id);
        return false;
    }
    printf("TCS34725: detected (ID=0x%02X)\n", id);

    // Integration time: 0xD5 = 101 ms
    tcs_write_reg(TCS34725_ATIME, 0xD5);
    // Gain: 4x
    tcs_write_reg(TCS34725_CONTROL, 0x01);

    // Power on + enable RGBC
    tcs_write_reg(TCS34725_ENABLE, TCS34725_ENABLE_PON);
    sleep_ms(3);
    tcs_write_reg(TCS34725_ENABLE, TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN);
    sleep_ms(101); // Wait for first integration cycle

    return true;
}

static bool tcs_read_rgbc(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c) {
    if (tcs_read16(TCS34725_CDATAL, c) < 0) return false;
    if (tcs_read16(TCS34725_RDATAL, r) < 0) return false;
    if (tcs_read16(TCS34725_GDATAL, g) < 0) return false;
    if (tcs_read16(TCS34725_BDATAL, b) < 0) return false;
    return true;
}

static bool in_color_range(uint16_t r, uint16_t g, uint16_t b, uint16_t c, const color_pwm_range_t *range) {
    return (r >= range->r_min && r <= range->r_max) &&
           (g >= range->g_min && g <= range->g_max) &&
           (b >= range->b_min && b <= range->b_max) &&
           (c >= range->c_min && c <= range->c_max);
}

static bool color_to_pwm_us(uint16_t r, uint16_t g, uint16_t b, uint16_t c, uint16_t *pwm_us, const char **label) {
    for (size_t i = 0; i < sizeof(color_pwm_ranges) / sizeof(color_pwm_ranges[0]); i++) {
        const color_pwm_range_t *range = &color_pwm_ranges[i];
        if (in_color_range(r, g, b, c, range)) {
            *pwm_us = range->pwm_us;
            *label = range->label;
            return true;
        }
    }
    return false;
}

// ── Console command processing ──

static void print_help(void) {
    printf("\n=== JohnsonCar Test Console ===\n");
    printf("Commands:\n");
    printf("  servo pos     - Print the servo's current commanded angle and pulse\n");
    printf("  servo <deg>   - Set the servo to a degree value (0-180)\n");
    printf("  servo raw <us>- Set the servo pulse directly in microseconds\n");
    printf("  servorawt <us> <ms> - Set a raw pulse for a timed duration, then return neutral\n");
    printf("  servo test    - Sweep the servo through degree test positions\n");
    printf("  motor <us>    - Set ESC pulse width (%u-%u, 1500=stop)\n", ESC_MIN_US, ESC_MAX_US);
    printf("  arm           - Arm ESC (send 1500 us neutral for 3s)\n");
    printf("  stop          - Stop motor (1500 us neutral)\n");
    printf("  color         - Read color sensor once\n");
    printf("  color loop    - Continuously read color (press Enter to stop)\n");
    printf("  color drive   - Color loop + auto PWM (press Enter to stop)\n");
    printf("  led on/off    - Toggle TCS34725 LED\n");
    printf("  help          - Show this help\n\n");
}

static void process_command(char *cmd) {
    // Trim trailing whitespace/newline
    size_t len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == '\n' || cmd[len - 1] == '\r' || cmd[len - 1] == ' ')) {
        cmd[--len] = '\0';
    }

    if (len == 0) return;

    if (strcmp(cmd, "help") == 0) {
        print_help();
    }
    else if (strncmp(cmd, "servorawt ", 10) == 0) {
        char *args = cmd + 10;
        char *end = NULL;

        long pulse_us = strtol(args, &end, 10);
        while (end && (*end == ' ' || *end == '\t')) {
            end++;
        }
        if (!end || end == args || *end == '\0') {
            printf("Usage: servorawt <us> <ms>\n");
            return;
        }

        char *duration_end = NULL;
        long duration_ms = strtol(end, &duration_end, 10);
        while (duration_end && (*duration_end == ' ' || *duration_end == '\t')) {
            duration_end++;
        }
        if (!duration_end || duration_end == end || *duration_end != '\0') {
            printf("Usage: servorawt <us> <ms>\n");
            return;
        }

        if (pulse_us < (long)servo_motor.duty_min_usec) pulse_us = (long)servo_motor.duty_min_usec;
        if (pulse_us > (long)servo_motor.duty_max_usec) pulse_us = (long)servo_motor.duty_max_usec;
        if (duration_ms < 0) duration_ms = 0;

        servo_raw_timed((uint32_t)pulse_us, (uint32_t)duration_ms);
        return;
    }
    else if (strncmp(cmd, "servo ", 6) == 0) {
        const char *servo_arg = cmd + 6;

        if (strcmp(servo_arg, "pos") == 0) {
            printf("Servo current position: %.0f deg (%lu us)\n",
                   servo_get_deg(&servo_motor),
                   (unsigned long)servo_deg_to_us(servo_get_deg(&servo_motor)));
            return;
        }

        if (strcmp(servo_arg, "test") == 0) {
            servo_test();
            return;
        }

        if (strncmp(servo_arg, "raw ", 4) == 0) {
            char *end = NULL;
            long pulse_us = strtol(servo_arg + 4, &end, 10);
            while (end && (*end == ' ' || *end == '\t')) {
                end++;
            }
            if (end && *end == '\0' && end != servo_arg + 4) {
                servo_set_raw_us((uint32_t)pulse_us);
                printf("Servo raw pulse set to %ld us\n", pulse_us);
                return;
            }
            printf("Invalid servo raw pulse. Use a value like 'servo raw 1500'\n");
            return;
        }

        char *end = NULL;
        float target_deg = strtof(servo_arg, &end);
        while (end && (*end == ' ' || *end == '\t')) {
            end++;
        }
        if (end && *end == '\0' && end != servo_arg) {
            servo_set_deg(&servo_motor, target_deg);
            printf("Servo set to %.0f deg (%lu us)\n",
                   servo_get_deg(&servo_motor),
                   (unsigned long)servo_deg_to_us(servo_get_deg(&servo_motor)));
            return;
        }

        printf("Unknown servo command: '%s' (type 'help')\n", cmd);
        return;
    }
    else if (strncmp(cmd, "motor ", 6) == 0) {
        int val = atoi(cmd + 6);
        if (val < (int)ESC_MIN_US || val > (int)ESC_MAX_US) {
            printf("Invalid: must be %u-%u\n", ESC_MIN_US, ESC_MAX_US);
            return;
        }
        esc_set_us((uint32_t)val);
        printf("ESC pulse set to %d us\n", val);
    }
    else if (strcmp(cmd, "arm") == 0) {
        printf("Arming ESC (1500 us neutral for 3s)...\n");
        esc_set_us(ESC_NEUTRAL_US);
        sleep_ms(3000);
        printf("ESC armed. Ready for throttle commands.\n");
    }
    else if (strcmp(cmd, "stop") == 0) {
        esc_set_us(ESC_NEUTRAL_US);
        printf("Motor stopped (1500 us neutral)\n");
    }
    else if (strcmp(cmd, "color") == 0) {
        uint16_t r, g, b, c;
        if (tcs_read_rgbc(&r, &g, &b, &c)) {
            printf("R:%5u  G:%5u  B:%5u  C:%5u\n", r, g, b, c);
        } else {
            printf("Color sensor read failed\n");
        }
    }
    else if (strcmp(cmd, "color loop") == 0) {
        printf("Color loop (press Enter to stop)...\n");
        while (true) {
            uint16_t r, g, b, c;
            if (tcs_read_rgbc(&r, &g, &b, &c)) {
                printf("R:%5u  G:%5u  B:%5u  C:%5u\n", r, g, b, c);
            }
            sleep_ms(200);
            // Check if user pressed a key to break
            int ch = getchar_timeout_us(0);
            if (ch != PICO_ERROR_TIMEOUT) break;
        }
        printf("Color loop stopped.\n");
    }
    else if (strcmp(cmd, "color drive") == 0) {
        printf("Color drive loop (press Enter to stop)...\n");
        while (true) {
            uint16_t r, g, b, c;
            if (tcs_read_rgbc(&r, &g, &b, &c)) {
                uint16_t pwm_us;
                const char *label = NULL;
                if (color_to_pwm_us(r, g, b, c, &pwm_us, &label)) {
                    esc_set_us(pwm_us);
                    printf("R:%5u  G:%5u  B:%5u  C:%5u  -> %s PWM=%u\n", r, g, b, c, label, pwm_us);
                    if (pwm_us == ESC_NEUTRAL_US) {
                        esc_set_us(ESC_NEUTRAL_US);
                        printf("Neutral detected. Motor set to 1500.\n");
                    }
                } else {
                    printf("R:%5u  G:%5u  B:%5u  C:%5u  -> no match\n", r, g, b, c);
                }
            } else {
                printf("Color sensor read failed\n");
            }
            sleep_ms(200);
            // Check if user pressed a key to break
            int ch = getchar_timeout_us(0);
            if (ch != PICO_ERROR_TIMEOUT) break;
        }
        printf("Color drive loop stopped.\n");
    }
    else if (strcmp(cmd, "led on") == 0) {
        gpio_put(TCS_LED_PIN, 1);
        printf("TCS LED ON\n");
    }
    else if (strcmp(cmd, "led off") == 0) {
        gpio_put(TCS_LED_PIN, 0);
        printf("TCS LED OFF\n");
    }
    else {
        printf("Unknown command: '%s' (type 'help')\n", cmd);
    }
}

int main() {
    stdio_init_all();

    // Init Wi-Fi chip (needed for Pico 2 W board to function properly)
    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        return -1;
    }

    // Wait for USB serial to connect
    sleep_ms(2000);

    printf("\n============================\n");
    printf("  JohnsonCar Test Console\n");
    printf("============================\n");

    // Init ESC
    printf("Initializing ESC on GP%d...\n", ESC_PIN);
    esc_init();
    printf("ESC initialized at 1500 us (neutral)\n");

    // Init MG90S servo
    printf("Initializing MG90S servo on GP%d...\n", SERVO_PIN);
    servo_setup();
    printf("Servo initialized at %.0f deg\n", servo_get_deg(&servo_motor));

    // Auto-arm: hold neutral for 3 seconds so ESC recognises neutral position
    printf("Arming ESC (hold 1500 us neutral for 3s)...\n");
    sleep_ms(3000);
    printf("ESC armed. Ready for throttle commands.\n");

    // Init color sensor
    printf("Initializing TCS34725 on I2C1 (SDA=GP%d, SCL=GP%d)...\n", TCS_SDA_PIN, TCS_SCL_PIN);
    bool color_ok = tcs_init();
    if (!color_ok) {
        printf("WARNING: TCS34725 not detected. Color commands will fail.\n");
    }

    print_help();

    // Main command loop
    char cmd_buf[64];
    uint8_t cmd_pos = 0;

    printf("> ");
    while (true) {
        int ch = getchar_timeout_us(100000); // 100 ms timeout
        if (ch == PICO_ERROR_TIMEOUT) continue;

        if (ch == '\r' || ch == '\n') {
            putchar('\n');
            cmd_buf[cmd_pos] = '\0';
            process_command(cmd_buf);
            cmd_pos = 0;
            printf("> ");
        }
        else if (ch == 127 || ch == 8) { // Backspace
            if (cmd_pos > 0) {
                cmd_pos--;
                printf("\b \b");
            }
        }
        else if (cmd_pos < sizeof(cmd_buf) - 1) {
            cmd_buf[cmd_pos++] = (char)ch;
            putchar(ch);
        }
    }

    return 0;
}
