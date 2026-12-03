// Motors: MCPWM H-bridge drive, PCNT quadrature encoders, per-wheel speed PID.
//
// Kept equal to the stock firmware so the ROS side (velocity watchdog gains, EKF)
// sees the same robot: 25 kHz PWM with a 400-tick period, a 200-tick dead zone
// added to any non-zero output, and an incremental PID on encoder counts per 10 ms.
// Wheel speeds come from kinematics.c: skid-steer (v -/+ w * half_track, as stock)
// or mecanum (CONFIG_RAINBOW_MECANUM).
//
// Differences: a wheel whose target is zero brakes and its PID resets (the stock
// PID hunted around zero through the dead zone), the motors stop when cmd_vel is
// silent for CONFIG_RAINBOW_CMD_TIMEOUT_MS, a runaway guard stops them all
// when a wheel at full power reads the opposite way to its target (a reversed
// encoder makes the PID push harder the faster the wheel turns), and a stall
// guard (stall_guard.c) cuts a wheel that sits at full power without turning,
// lets it rest, then lets it try again. On mecanum wheels a cut wheel holds the
// other three too: three mecanum wheels drive the robot sideways or round.

#include <math.h>
#include <string.h>

#include "bdc_motor.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "kinematics.h"
#include "rainbow.h"
#include "stall_guard.h"

#define PWM_RESOLUTION_HZ 10000000
#define PWM_FREQ_HZ 25000
#define PWM_PERIOD_TICKS (PWM_RESOLUTION_HZ / PWM_FREQ_HZ)  // 400
#define PWM_DEAD_ZONE 200
#define PID_OUTPUT_MAX (PWM_PERIOD_TICKS - PWM_DEAD_ZONE)  // 200
#define PID_PERIOD_MS 10
#define PCNT_LIMIT 1000
#define RUNAWAY_PERIODS 30  // 0.3 s at full power the wrong way
#define RUNAWAY_BEEP_MS 500
#define STALL_BEEP_MS 100

typedef struct {
    int pwm_a;     // GPIO driven for forward
    int pwm_b;
    int group;     // MCPWM group (3 timers each: M1-M3 in 0, M4 in 1)
    int enc_a;
    int enc_b;
    int enc_sign;  // +1, or -1 where the encoder counts backward for a forward wheel
} wheel_pins_t;

// M1 and M2 (left side) are wired mirrored: their B pin drives forward.
// M3 and M4 (right side) have their encoders mirrored instead: turned forward by
// hand they count down (2026-11-27; the right PID ran away to full power).
static const wheel_pins_t PINS[RAINBOW_NUM_WHEELS] = {
    {.pwm_a = 5, .pwm_b = 4, .group = 0, .enc_a = 6, .enc_b = 7, .enc_sign = 1},
    {.pwm_a = 16, .pwm_b = 15, .group = 0, .enc_a = 47, .enc_b = 48, .enc_sign = 1},
    {.pwm_a = 9, .pwm_b = 10, .group = 0, .enc_a = 11, .enc_b = 12, .enc_sign = -1},
    {.pwm_a = 13, .pwm_b = 14, .group = 1, .enc_a = 1, .enc_b = 2, .enc_sign = -1},
};

typedef struct {
    float e1, e2, out;
} pid_state_t;

static bdc_motor_handle_t s_motor[RAINBOW_NUM_WHEELS];
static pcnt_unit_handle_t s_pcnt[RAINBOW_NUM_WHEELS];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static float s_target_counts[RAINBOW_NUM_WHEELS];  // counts per PID period
static int64_t s_last_command_us;
static bool s_fault;  // runaway: all wheels stopped until a zero command
static volatile int16_t s_output[RAINBOW_NUM_WHEELS];  // last PID output, for diagnostics
static volatile float s_applied_target[RAINBOW_NUM_WHEELS];
static volatile int s_test_percent;  // fixed-duty test, 0 = off
static volatile int64_t s_test_until_us;
static volatile motor_load_t s_load[RAINBOW_NUM_WHEELS];  // since boot; written by motor_task only

static volatile float s_gain[MOTOR_NUM_GAINS];  // kp, ki, kd, kf
static float s_m_per_count;
static kin_config_t s_kin;
static float s_max_speed;
static stall_config_t s_stall;

float motors_metres_per_count(void) { return s_m_per_count; }
const kin_config_t *motors_kinematics(void) { return &s_kin; }
float motors_get_gain(motor_gain_t g) { return s_gain[g]; }
void motors_set_gain(motor_gain_t g, float value) { s_gain[g] = value; }  // one aligned float: atomic

static void pcnt_init_one(int i)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_LIMIT,
        .low_limit = -PCNT_LIMIT,
        .flags.accum_count = true,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &s_pcnt[i]));
    pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_pcnt[i], &filter));

    pcnt_chan_config_t a_cfg = {.edge_gpio_num = PINS[i].enc_a, .level_gpio_num = PINS[i].enc_b};
    pcnt_chan_config_t b_cfg = {.edge_gpio_num = PINS[i].enc_b, .level_gpio_num = PINS[i].enc_a};
    pcnt_channel_handle_t a, b;
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt[i], &a_cfg, &a));
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt[i], &b_cfg, &b));
    // Full quadrature (x4).
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                 PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                  PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(s_pcnt[i], PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(s_pcnt[i], -PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_enable(s_pcnt[i]));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_pcnt[i]));
    ESP_ERROR_CHECK(pcnt_unit_start(s_pcnt[i]));
}

static void motor_init_one(int i)
{
    bdc_motor_config_t cfg = {
        .pwm_freq_hz = PWM_FREQ_HZ,
        .pwma_gpio_num = PINS[i].pwm_a,
        .pwmb_gpio_num = PINS[i].pwm_b,
    };
    bdc_motor_mcpwm_config_t mcpwm_cfg = {
        .group_id = PINS[i].group,
        .resolution_hz = PWM_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(bdc_motor_new_mcpwm_device(&cfg, &mcpwm_cfg, &s_motor[i]));
    ESP_ERROR_CHECK(bdc_motor_enable(s_motor[i]));
    ESP_ERROR_CHECK(bdc_motor_brake(s_motor[i]));
}

// output in PWM ticks before the dead zone, signed.
static void motor_drive(int i, int output)
{
    if (output == 0) {
        bdc_motor_brake(s_motor[i]);
        return;
    }
    int ticks = abs(output) + PWM_DEAD_ZONE;
    if (ticks > PWM_PERIOD_TICKS) ticks = PWM_PERIOD_TICKS;
    if (output > 0) {
        bdc_motor_forward(s_motor[i]);
    } else {
        bdc_motor_reverse(s_motor[i]);
    }
    bdc_motor_set_speed(s_motor[i], (uint32_t)ticks);
}

// Incremental PID, as Espressif's pid_ctrl (PID_CAL_TYPE_INCREMENTAL) used by the stock firmware.
// Plus feedforward kf * target; the PID's part is clamped so the sum stays within
// the output range (no windup past it).
static float pid_step(pid_state_t *p, float target, float error)
{
    float kp = s_gain[MOTOR_GAIN_KP], ki = s_gain[MOTOR_GAIN_KI], kd = s_gain[MOTOR_GAIN_KD];
    float ff = s_gain[MOTOR_GAIN_KF] * target;
    if (ff > PID_OUTPUT_MAX) ff = PID_OUTPUT_MAX;
    if (ff < -PID_OUTPUT_MAX) ff = -PID_OUTPUT_MAX;
    p->out += kp * (error - p->e1) + ki * error + kd * (error - 2.0f * p->e1 + p->e2);
    if (p->out > PID_OUTPUT_MAX - ff) p->out = PID_OUTPUT_MAX - ff;
    if (p->out < -PID_OUTPUT_MAX - ff) p->out = -PID_OUTPUT_MAX - ff;
    p->e2 = p->e1;
    p->e1 = error;
    return p->out + ff;
}

static int read_count(int i)
{
    int c = 0;
    pcnt_unit_get_count(s_pcnt[i], &c);
    return c * PINS[i].enc_sign;
}

// Load counters, once per PID period per wheel: out is what the wheel gets (0
// when cut), cut whether the stall guard holds it off.
static void count_load(int i, float out, bool cut, bool new_cut)
{
    volatile motor_load_t *l = &s_load[i];
    if (out != 0.0f || cut) l->driven_ms += PID_PERIOD_MS;
    if (fabsf(out) >= s_stall.high_output) l->full_ms += PID_PERIOD_MS;
    if (cut) l->cut_ms += PID_PERIOD_MS;
    if (new_cut) l->cuts++;
}

static void motor_task(void *arg)
{
    pid_state_t pid[RAINBOW_NUM_WHEELS] = {0};
    int wrong_way[RAINBOW_NUM_WHEELS] = {0};
    stall_guard_t stall[RAINBOW_NUM_WHEELS] = {0};
    int last[RAINBOW_NUM_WHEELS];
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) last[i] = read_count(i);

    TickType_t wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PID_PERIOD_MS));

        float target[RAINBOW_NUM_WHEELS];
        int64_t now = esp_timer_get_time();
        taskENTER_CRITICAL(&s_lock);
        if (now - s_last_command_us > (int64_t)CONFIG_RAINBOW_CMD_TIMEOUT_MS * 1000) {
            memset(s_target_counts, 0, sizeof(s_target_counts));
        }
        if (s_fault) memset(s_target_counts, 0, sizeof(s_target_counts));
        memcpy(target, s_target_counts, sizeof(target));
        taskEXIT_CRITICAL(&s_lock);

        for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) s_applied_target[i] = target[i];
        int test = s_test_percent;
        if (test != 0 && now > s_test_until_us) {
            s_test_percent = test = 0;
            for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
                memset(&stall[i], 0, sizeof(stall[i]));
                s_output[i] = 0;
                motor_drive(i, 0);
            }
        }
        if (test != 0) {  // fixed duty from the ESP itself: no cmd_vel, no PID
            uint32_t ticks = (uint32_t)(abs(test) * PWM_PERIOD_TICKS / 100);
            int16_t test_out = (int16_t)((test > 0 ? 1 : -1) * ((int)ticks - PWM_DEAD_ZONE));
            for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
                int c = read_count(i);
                float measured = (float)(c - last[i]);
                last[i] = c;
                memset(&pid[i], 0, sizeof(pid[i]));
                wrong_way[i] = 0;
                if (stall_guard_step(&stall[i], &s_stall, (float)test, test_out, measured)) {
                    bool new_cut = stall[i].rest == s_stall.rest_periods;
                    if (new_cut) beep_command(STALL_BEEP_MS);
                    count_load(i, 0.0f, true, new_cut);
                    s_output[i] = 0;
                    motor_drive(i, 0);
                    continue;
                }
                count_load(i, test_out, false, false);
                if (test > 0) {
                    bdc_motor_forward(s_motor[i]);
                } else {
                    bdc_motor_reverse(s_motor[i]);
                }
                bdc_motor_set_speed(s_motor[i], ticks);
                s_output[i] = test_out;
            }
            continue;
        }
        bool hold = false;  // mecanum: another wheel is cut, hold this one too
        if (s_kin.mecanum) {
            for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
                if (stall[i].rest > 0) hold = true;
            }
        }
        for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
            int c = read_count(i);
            float measured = (float)(c - last[i]);
            last[i] = c;
            if (hold && stall[i].rest == 0 && target[i] != 0.0f) {
                memset(&pid[i], 0, sizeof(pid[i]));  // no windup while held
                wrong_way[i] = 0;
                count_load(i, 0.0f, false, false);
                s_output[i] = 0;
                motor_drive(i, 0);
                continue;
            }
            if (target[i] == 0.0f) {
                memset(&pid[i], 0, sizeof(pid[i]));
                memset(&stall[i], 0, sizeof(stall[i]));
                wrong_way[i] = 0;
                s_output[i] = 0;
                motor_drive(i, 0);
                continue;
            }
            float out = pid_step(&pid[i], target[i], target[i] - measured);
            bool saturated = fabsf(out) >= PID_OUTPUT_MAX;
            if (saturated && measured * target[i] < 0.0f) {
                wrong_way[i]++;
            } else {
                wrong_way[i] = 0;
            }
            if (wrong_way[i] >= RUNAWAY_PERIODS) {
                beep_command(RUNAWAY_BEEP_MS);  // no console: the buzzer says it
                taskENTER_CRITICAL(&s_lock);
                s_fault = true;
                memset(s_target_counts, 0, sizeof(s_target_counts));
                taskEXIT_CRITICAL(&s_lock);
                for (int j = 0; j < RAINBOW_NUM_WHEELS; j++) {
                    memset(&pid[j], 0, sizeof(pid[j]));
                    memset(&stall[j], 0, sizeof(stall[j]));
                    wrong_way[j] = 0;
                    s_output[j] = 0;
                    motor_drive(j, 0);
                }
                break;
            }
            if (stall_guard_step(&stall[i], &s_stall, target[i], out, measured)) {
                bool new_cut = stall[i].rest == s_stall.rest_periods;
                if (new_cut) beep_command(STALL_BEEP_MS);
                count_load(i, 0.0f, true, new_cut);
                memset(&pid[i], 0, sizeof(pid[i]));  // ramps up from zero on the retry
                s_output[i] = 0;
                motor_drive(i, 0);
                continue;
            }
            count_load(i, out, false, false);
            s_output[i] = (int16_t)out;
            motor_drive(i, (int)out);
        }
    }
}

void motors_command(float vx, float vy, float w)
{
    float wheel[RAINBOW_NUM_WHEELS];
    kin_wheels(&s_kin, vx, vy, w, s_max_speed, wheel);
    float per_period = s_m_per_count * (1000.0f / PID_PERIOD_MS);  // m/s per count/period
    bool zero = true;
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
        if (wheel[i] != 0.0f) zero = false;
    }
    taskENTER_CRITICAL(&s_lock);
    if (zero) s_fault = false;
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) s_target_counts[i] = wheel[i] / per_period;
    s_last_command_us = esp_timer_get_time();
    taskEXIT_CRITICAL(&s_lock);
}

void motors_stop(void)
{
    taskENTER_CRITICAL(&s_lock);
    memset(s_target_counts, 0, sizeof(s_target_counts));
    taskEXIT_CRITICAL(&s_lock);
}

void motors_pwm_test(int percent)
{
    if (percent > 100) percent = 100;
    if (percent < -100) percent = -100;
    s_test_until_us = esp_timer_get_time() + (int64_t)PWM_TEST_S * 1000000;
    s_test_percent = percent;
    if (percent == 0) {
        s_test_until_us = 0;
    }
}

bool motors_get_debug(int16_t output[RAINBOW_NUM_WHEELS], float target[RAINBOW_NUM_WHEELS])
{
    bool active = s_test_percent != 0;
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
        output[i] = s_output[i];
        target[i] = s_applied_target[i];
        if (target[i] != 0.0f) active = true;
    }
    return active;
}

void motors_get_load(motor_load_t load[RAINBOW_NUM_WHEELS])
{
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {  // aligned 32-bit fields: each read is atomic
        load[i].driven_ms = s_load[i].driven_ms;
        load[i].full_ms = s_load[i].full_ms;
        load[i].cut_ms = s_load[i].cut_ms;
        load[i].cuts = s_load[i].cuts;
    }
}

void motors_get_counts(int64_t counts[RAINBOW_NUM_WHEELS])
{
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) counts[i] = read_count(i);
}

void motors_init(void)
{
    s_gain[MOTOR_GAIN_KP] = CONFIG_RAINBOW_PID_KP_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KI] = CONFIG_RAINBOW_PID_KI_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KD] = CONFIG_RAINBOW_PID_KD_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KF] = CONFIG_RAINBOW_PID_KF_X100 / 100.0f;
    s_m_per_count = CONFIG_RAINBOW_WHEEL_CIRCUMFERENCE_UM / 1e6f / CONFIG_RAINBOW_ENCODER_COUNTS_PER_REV;
#ifdef CONFIG_RAINBOW_MECANUM
    s_kin.mecanum = true;
#endif
    s_kin.half_track = CONFIG_RAINBOW_HALF_TRACK_MM / 1000.0f;
    s_kin.k = CONFIG_RAINBOW_MECANUM_K_MM / 1000.0f;
    s_max_speed = CONFIG_RAINBOW_MAX_WHEEL_SPEED_MM_S / 1000.0f;
    s_stall.high_output = PID_OUTPUT_MAX * CONFIG_RAINBOW_STALL_OUTPUT_PCT / 100.0f;
    s_stall.stall_periods = CONFIG_RAINBOW_STALL_MS / PID_PERIOD_MS;
    // counts the wheel turns in stall_periods at the minimum speed
    s_stall.min_counts = (int)(CONFIG_RAINBOW_STALL_MIN_SPEED_MM_S / 1000.0f * CONFIG_RAINBOW_STALL_MS /
                               1000.0f / s_m_per_count);
    s_stall.rest_periods = CONFIG_RAINBOW_STALL_REST_MS / PID_PERIOD_MS;
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
        pcnt_init_one(i);
        motor_init_one(i);
    }
    xTaskCreatePinnedToCore(motor_task, "motors", 4096, NULL, 10, NULL, 1);
}
