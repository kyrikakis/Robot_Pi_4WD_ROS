// Motors: MCPWM H-bridge drive, PCNT quadrature encoders, per-wheel speed PID.
//
// Kept equal to the stock firmware so the ROS side (velocity watchdog gains, EKF)
// sees the same robot: 25 kHz PWM with a 400-tick period, a 200-tick dead zone
// added to any non-zero output, and an incremental PID on encoder counts per 10 ms.
// Wheel speeds come from kinematics.c: skid-steer (v -/+ w * half_track, as stock)
// or mecanum, switched live by the kinematics parameter (0 skid-steer, the default;
// 1 mecanum, for teleop).
//
// Differences: a wheel whose target is zero brakes and its PID resets (the stock
// PID hunted around zero through the dead zone), the motors stop when cmd_vel is
// silent for CONFIG_RAINBOW_CMD_TIMEOUT_MS, a runaway guard stops them all
// when a wheel at full power reads the opposite way to its target (a reversed
// encoder makes the PID push harder the faster the wheel turns), and a stall
// guard (stall_guard.c) cuts a wheel that sits at full power without turning,
// lets it rest, then lets it try again. On mecanum wheels a cut wheel holds the
// other three too: three mecanum wheels drive the robot sideways or round.
//
// Since 2026-12-07 (new motors): a heat guard limits a wheel that spends too long
// near full power even while turning (carpet grinding, which the stall guard
// misses), repeated stall cuts lock all motors out for a while, and the duty is
// capped so the motors never see more than motor_max_mv (7.4 V rated, the pack is
// 8.0 V full). The guards, limits and the calibration (wheel circumference,
// mecanum k, sideways scale) are live parameters (motors_set_cfg); the build
// options are only their boot values.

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
#define LOCKOUT_BEEP_MS 1000
#define LOCKOUT_WINDOW_US 30000000LL
#define LOCKOUT_MAX_EVENTS 10
#define SUPPLY_PERIODS 50  // re-read the battery every 0.5 s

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
static volatile float s_heat[RAINBOW_NUM_WHEELS];         // heat guard, for diagnostics
static volatile bool s_heat_limited[RAINBOW_NUM_WHEELS];
static volatile int64_t s_lockout_until_us;
static volatile uint32_t s_lockouts;

static volatile float s_gain[MOTOR_NUM_GAINS];  // kp, ki, kd, kf
static volatile float s_m_per_count;
static kin_config_t s_kin;
static volatile float s_max_speed;
static volatile int s_cfg[MOTOR_NUM_CFG];

// name, min, max; boot values from the build options in motors_init().
static const motor_cfg_info_t CFG_INFO[MOTOR_NUM_CFG] = {
    [MCFG_STALL_MS] = {"stall_ms", 200, 5000},
    [MCFG_STALL_OUTPUT_PCT] = {"stall_output_pct", 30, 100},
    [MCFG_STALL_MIN_SPEED_MM_S] = {"stall_min_speed_mm_s", 0, 200},
    [MCFG_STALL_REST_MS] = {"stall_rest_ms", 500, 20000},
    [MCFG_HEAT_OUTPUT_PCT] = {"heat_output_pct", 30, 100},
    [MCFG_HEAT_BUDGET_MS] = {"heat_budget_ms", 500, 60000},
    [MCFG_HEAT_COOL_PCT] = {"heat_cool_pct", 1, 100},
    [MCFG_HEAT_LIMIT_PCT] = {"heat_limit_pct", 0, 100},
    [MCFG_LOCKOUT_CUTS] = {"lockout_cuts", 0, LOCKOUT_MAX_EVENTS},
    [MCFG_LOCKOUT_MS] = {"lockout_ms", 1000, 120000},
    [MCFG_MOTOR_MAX_MV] = {"motor_max_mv", 3000, 12000},
    [MCFG_MAX_WHEEL_SPEED_MM_S] = {"max_wheel_speed_mm_s", 100, 2000},
    [MCFG_WHEEL_CIRCUMFERENCE_UM] = {"wheel_circumference_um", 100000, 300000},
    [MCFG_MECANUM_K_MM] = {"mecanum_k_mm", 50, 250},
    [MCFG_LATERAL_SCALE_PCT] = {"lateral_scale_pct", 30, 150},
    [MCFG_PWM_TEST_MODE] = {"pwm_test_mode", 0, 2222},
    [MCFG_WHEEL_ORDER] = {"wheel_order", 1234, 4321},
    [MCFG_MECANUM_ROLLERS] = {"mecanum_rollers", 1111, 2222},
    [MCFG_MECANUM_HALF_WHEELBASE_MM] = {"mecanum_half_wheelbase_mm", 20, 200},
    [MCFG_KINEMATICS] = {"kinematics", 0, 1},
    [MCFG_HALF_TRACK_MM] = {"half_track_mm", 50, 300},
};

float motors_metres_per_count(void) { return s_m_per_count; }
const kin_config_t *motors_kinematics(void) { return &s_kin; }
float motors_get_gain(motor_gain_t g) { return s_gain[g]; }
void motors_set_gain(motor_gain_t g, float value) { s_gain[g] = value; }  // one aligned float: atomic
const motor_cfg_info_t *motors_cfg_info(motor_cfg_t c) { return &CFG_INFO[c]; }
int motors_get_cfg(motor_cfg_t c) { return s_cfg[c]; }

// wheel_order: the motor channel (1..4, M1..M4) of each logical wheel, as the
// digits LF LR RF RR; 1234 = as wired by the pin map. Kinematics, odometry and
// /wheels are logical; the load counters stay per channel.
static volatile int s_chan[RAINBOW_NUM_WHEELS] = {0, 1, 2, 3};

static bool order_digits(int v, int chan[RAINBOW_NUM_WHEELS])
{
    int seen = 0;
    for (int l = RAINBOW_NUM_WHEELS - 1; l >= 0; l--) {
        int d = v % 10;
        v /= 10;
        if (d < 1 || d > RAINBOW_NUM_WHEELS || (seen & (1 << d))) return false;
        seen |= 1 << d;
        chan[l] = d - 1;
    }
    return v == 0;
}

static void apply_cfg(void)
{
    int chan[RAINBOW_NUM_WHEELS];
    if (order_digits(s_cfg[MCFG_WHEEL_ORDER], chan)) {
        for (int l = 0; l < RAINBOW_NUM_WHEELS; l++) s_chan[l] = chan[l];
    }
    s_m_per_count = s_cfg[MCFG_WHEEL_CIRCUMFERENCE_UM] / 1e6f / CONFIG_RAINBOW_ENCODER_COUNTS_PER_REV;
    s_kin.k = s_cfg[MCFG_MECANUM_K_MM] / 1000.0f;
    s_kin.lat_scale = s_cfg[MCFG_LATERAL_SCALE_PCT] / 100.0f;
    // mecanum_rollers: roller sign per wheel LF LR RF RR, 1 = -1, 2 = +1 (1221 the usual X)
    int code = s_cfg[MCFG_MECANUM_ROLLERS];
    for (int l = RAINBOW_NUM_WHEELS - 1; l >= 0; l--) {
        s_kin.roller[l] = (code % 10) == 2 ? 1 : -1;
        code /= 10;
    }
    s_kin.a = s_cfg[MCFG_MECANUM_HALF_WHEELBASE_MM] / 1000.0f;
    s_kin.half_track = s_cfg[MCFG_HALF_TRACK_MM] / 1000.0f;
    s_kin.mecanum = s_cfg[MCFG_KINEMATICS] == 1;
    kin_update(&s_kin);
    s_max_speed = s_cfg[MCFG_MAX_WHEEL_SPEED_MM_S] / 1000.0f;
}

bool motors_set_cfg(motor_cfg_t c, int value)
{
    if (c < 0 || c >= MOTOR_NUM_CFG) return false;
    if (value < CFG_INFO[c].min || value > CFG_INFO[c].max) return false;
    int chan[RAINBOW_NUM_WHEELS];
    if (c == MCFG_WHEEL_ORDER && !order_digits(value, chan)) return false;
    if (c == MCFG_MECANUM_ROLLERS) {
        for (int v = value; v > 0; v /= 10) {
            if (v % 10 != 1 && v % 10 != 2) return false;
        }
    }
    if ((c == MCFG_WHEEL_ORDER || c == MCFG_KINEMATICS) && value != s_cfg[c]) {
        motors_stop();  // the targets were for the old order / kinematics
    }
    s_cfg[c] = value;  // aligned int: atomic; the motor task reads the guards each period
    apply_cfg();
    return true;
}

// pwm_test_mode: each channel's sign (index M1..M4). Logical patterns (through
// wheel_order): 0 forward, 1 strafe left, 2 turn left; 11..14 one logical wheel
// alone (LF, LR, RF, RR), forward. >= 100: raw channels, one digit each for
// M1..M4 (zero-padded: 201 = 0201): 0 off, 1 forward, 2 backward (e.g. 2112).
static void test_signs(int mode, int sign[RAINBOW_NUM_WHEELS])
{
    if (mode >= 100) {
        for (int i = RAINBOW_NUM_WHEELS - 1; i >= 0; i--) {
            int d = mode % 10;
            mode /= 10;
            sign[i] = d == 1 ? 1 : d == 2 ? -1 : 0;
        }
        return;
    }
    for (int l = 0; l < RAINBOW_NUM_WHEELS; l++) {
        int v;
        if (mode >= 11 && mode <= 14) {  // other values below 100: forward
            v = (l == mode - 11) ? 1 : 0;
        } else {
            v = (mode == 1 || mode == 2) ? 0 : 1;
            if (mode == 1 || mode == 2) {  // the kinematics' strafe left / turn left, signs only
                float w[RAINBOW_NUM_WHEELS], peak = 0.0f;
                kin_wheels(&s_kin, 0.0f, mode == 1 ? 0.1f : 0.0f, mode == 2 ? 1.0f : 0.0f, 10.0f, w);
                for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) peak = fmaxf(peak, fabsf(w[i]));
                v = fabsf(w[l]) < 0.3f * peak ? 0 : (w[l] > 0 ? 1 : -1);
            }
        }
        sign[s_chan[l]] = v;
    }
}

// Highest PID output (ticks past the dead zone) that keeps the motors at or below
// motor_max_mv on the battery's voltage.
static float supply_max_output(void)
{
    float v = battery_volts();
    if (v < 3.0f) return PID_OUTPUT_MAX;  // no reading yet
    float duty = s_cfg[MCFG_MOTOR_MAX_MV] / 1000.0f / v;
    if (duty >= 1.0f) return PID_OUTPUT_MAX;
    float out = duty * PWM_PERIOD_TICKS - PWM_DEAD_ZONE;
    return out < 0.0f ? 0.0f : out;
}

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
static float pid_step(pid_state_t *p, float target, float error, float max_out)
{
    float kp = s_gain[MOTOR_GAIN_KP], ki = s_gain[MOTOR_GAIN_KI], kd = s_gain[MOTOR_GAIN_KD];
    float ff = s_gain[MOTOR_GAIN_KF] * target;
    if (ff > max_out) ff = max_out;
    if (ff < -max_out) ff = -max_out;
    p->out += kp * (error - p->e1) + ki * error + kd * (error - 2.0f * p->e1 + p->e2);
    if (p->out > max_out - ff) p->out = max_out - ff;
    if (p->out < -max_out - ff) p->out = -max_out - ff;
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
static float s_full_output = PID_OUTPUT_MAX * 0.9f;  // "full power" for the load counters

static void count_load(int i, float out, bool cut, bool new_cut)
{
    volatile motor_load_t *l = &s_load[i];
    if (out != 0.0f || cut) l->driven_ms += PID_PERIOD_MS;
    if (fabsf(out) >= s_full_output) l->full_ms += PID_PERIOD_MS;
    if (cut) l->cut_ms += PID_PERIOD_MS;
    if (new_cut) l->cuts++;
}

// Stops every wheel and resets its PID and stall state (not its heat).
static void all_off(pid_state_t pid[], stall_guard_t stall[], int wrong_way[])
{
    for (int j = 0; j < RAINBOW_NUM_WHEELS; j++) {
        memset(&pid[j], 0, sizeof(pid[j]));
        memset(&stall[j], 0, sizeof(stall[j]));
        wrong_way[j] = 0;
        s_output[j] = 0;
        motor_drive(j, 0);
    }
}

static void motor_task(void *arg)
{
    pid_state_t pid[RAINBOW_NUM_WHEELS] = {0};
    int wrong_way[RAINBOW_NUM_WHEELS] = {0};
    stall_guard_t stall[RAINBOW_NUM_WHEELS] = {0};
    heat_guard_t heat[RAINBOW_NUM_WHEELS] = {0};
    int64_t cut_events[LOCKOUT_MAX_EVENTS] = {0};  // times of recent stall cuts (ring)
    int cut_next = 0;
    float supply_max = PID_OUTPUT_MAX;
    int supply_count = 0;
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

        // This period's limits, from the live configuration.
        if (supply_count-- <= 0) {
            supply_max = supply_max_output();
            supply_count = SUPPLY_PERIODS;
        }
        s_full_output = supply_max * 0.9f;
        heat_config_t heat_cfg = {
            .high_output = supply_max * s_cfg[MCFG_HEAT_OUTPUT_PCT] / 100.0f,
            .budget = s_cfg[MCFG_HEAT_BUDGET_MS] / (float)PID_PERIOD_MS,
            .cool = s_cfg[MCFG_HEAT_COOL_PCT] / 100.0f,
        };
        float heat_limit = supply_max * s_cfg[MCFG_HEAT_LIMIT_PCT] / 100.0f;
        if (heat_limit > heat_cfg.high_output * 0.9f) heat_limit = heat_cfg.high_output * 0.9f;  // must cool
        float m_per_count = s_m_per_count;
        int stall_ms = s_cfg[MCFG_STALL_MS];
        int rest_periods = s_cfg[MCFG_STALL_REST_MS] / PID_PERIOD_MS;
        int new_cuts = 0;

        for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) s_applied_target[i] = target[i];
        int test = s_test_percent;
        if (test != 0 && now > s_test_until_us) {
            s_test_percent = test = 0;
            all_off(pid, stall, wrong_way);
        }
        bool locked = now < s_lockout_until_us;
        if (locked && test != 0) s_test_percent = test = 0;

        float measured[RAINBOW_NUM_WHEELS], max_out[RAINBOW_NUM_WHEELS];
        stall_config_t stall_cfg[RAINBOW_NUM_WHEELS];
        for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
            int c = read_count(i);
            measured[i] = (float)(c - last[i]);
            last[i] = c;
            max_out[i] = heat[i].limited ? heat_limit : supply_max;
            stall_cfg[i] = (stall_config_t){
                .high_output = max_out[i] * s_cfg[MCFG_STALL_OUTPUT_PCT] / 100.0f,
                .stall_periods = stall_ms / PID_PERIOD_MS,
                .min_counts = (int)(s_cfg[MCFG_STALL_MIN_SPEED_MM_S] / 1000.0f * stall_ms / 1000.0f / m_per_count),
                .rest_periods = rest_periods,
            };
            if (stall_cfg[i].high_output < 1.0f) stall_cfg[i].high_output = 1.0f;
        }
        float applied[RAINBOW_NUM_WHEELS] = {0};  // what each wheel got, for the heat guard

        if (locked) {
            all_off(pid, stall, wrong_way);
        } else if (test != 0) {  // fixed duty from the ESP itself: no cmd_vel, no PID
            int sign[RAINBOW_NUM_WHEELS];
            test_signs(s_cfg[MCFG_PWM_TEST_MODE], sign);
            for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
                memset(&pid[i], 0, sizeof(pid[i]));
                wrong_way[i] = 0;
                int t = test * sign[i];
                if (t == 0) {
                    s_output[i] = 0;
                    motor_drive(i, 0);
                    continue;
                }
                int ticks = abs(t) * PWM_PERIOD_TICKS / 100;
                int cap = (int)max_out[i] + PWM_DEAD_ZONE;
                if (ticks > cap) ticks = cap;
                int16_t test_out = (int16_t)((t > 0 ? 1 : -1) * (ticks - PWM_DEAD_ZONE));  // < 0 under the dead zone
                float out_equiv = ticks > PWM_DEAD_ZONE ? (float)(ticks - PWM_DEAD_ZONE) * (t > 0 ? 1 : -1) : 0.0f;
                if (stall_guard_step(&stall[i], &stall_cfg[i], (float)t, out_equiv, measured[i])) {
                    bool new_cut = stall[i].rest == rest_periods;
                    if (new_cut) new_cuts++;
                    count_load(i, 0.0f, true, new_cut);
                    s_output[i] = 0;
                    motor_drive(i, 0);
                    continue;
                }
                count_load(i, out_equiv != 0.0f ? out_equiv : 1.0f, false, false);
                if (t > 0) {
                    bdc_motor_forward(s_motor[i]);
                } else {
                    bdc_motor_reverse(s_motor[i]);
                }
                bdc_motor_set_speed(s_motor[i], (uint32_t)ticks);
                s_output[i] = test_out;
                applied[i] = out_equiv;
            }
        } else {
            bool hold = false;  // mecanum: another wheel is cut, hold this one too
            if (s_kin.mecanum) {
                for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
                    if (stall[i].rest > 0) hold = true;
                }
            }
            for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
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
                float out = pid_step(&pid[i], target[i], target[i] - measured[i], max_out[i]);
                bool saturated = fabsf(out) >= max_out[i] - 0.5f;
                if (saturated && measured[i] * target[i] < 0.0f) {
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
                    all_off(pid, stall, wrong_way);
                    memset(applied, 0, sizeof(applied));
                    break;
                }
                if (stall_guard_step(&stall[i], &stall_cfg[i], target[i], out, measured[i])) {
                    bool new_cut = stall[i].rest == rest_periods;
                    if (new_cut) new_cuts++;
                    count_load(i, 0.0f, true, new_cut);
                    memset(&pid[i], 0, sizeof(pid[i]));  // ramps up from zero on the retry
                    s_output[i] = 0;
                    motor_drive(i, 0);
                    continue;
                }
                count_load(i, out, false, false);
                s_output[i] = (int16_t)out;
                motor_drive(i, (int)out);
                applied[i] = out;
            }
        }

        // Heat: every wheel, every period, so it cools while resting too.
        for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
            heat_guard_step(&heat[i], &heat_cfg, applied[i]);
            s_heat[i] = heat[i].heat;
            s_heat_limited[i] = heat[i].limited;
        }

        // Lockout: lockout_cuts stall cuts within 30 s stop every motor for lockout_ms.
        if (new_cuts > 0) {
            beep_command(STALL_BEEP_MS);
            cut_events[cut_next] = now;
            cut_next = (cut_next + 1) % LOCKOUT_MAX_EVENTS;
            int n = s_cfg[MCFG_LOCKOUT_CUTS], recent = 0;
            for (int k = 0; k < LOCKOUT_MAX_EVENTS; k++) {
                if (cut_events[k] != 0 && now - cut_events[k] < LOCKOUT_WINDOW_US) recent++;
            }
            if (n > 0 && recent >= n) {
                s_lockout_until_us = now + (int64_t)s_cfg[MCFG_LOCKOUT_MS] * 1000;
                s_lockouts++;
                memset(cut_events, 0, sizeof(cut_events));
                s_test_percent = 0;
                beep_command(LOCKOUT_BEEP_MS);
                all_off(pid, stall, wrong_way);
            }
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
    for (int l = 0; l < RAINBOW_NUM_WHEELS; l++) s_target_counts[s_chan[l]] = wheel[l] / per_period;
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
    for (int l = 0; l < RAINBOW_NUM_WHEELS; l++) {
        output[l] = s_output[s_chan[l]];
        target[l] = s_applied_target[s_chan[l]];
        if (target[l] != 0.0f) active = true;
    }
    return active;
}

void motors_get_guards(int32_t heat_pct[RAINBOW_NUM_WHEELS], bool *locked, uint32_t *lockouts)
{
    float budget = s_cfg[MCFG_HEAT_BUDGET_MS] / (float)PID_PERIOD_MS;
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
        int c = s_chan[i];
        heat_pct[i] = (int32_t)lroundf(100.0f * s_heat[c] / budget) * (s_heat_limited[c] ? -1 : 1);
    }
    *locked = esp_timer_get_time() < s_lockout_until_us;
    *lockouts = s_lockouts;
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
    for (int l = 0; l < RAINBOW_NUM_WHEELS; l++) counts[l] = read_count(s_chan[l]);
}

void motors_init(void)
{
    s_gain[MOTOR_GAIN_KP] = CONFIG_RAINBOW_PID_KP_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KI] = CONFIG_RAINBOW_PID_KI_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KD] = CONFIG_RAINBOW_PID_KD_X100 / 100.0f;
    s_gain[MOTOR_GAIN_KF] = CONFIG_RAINBOW_PID_KF_X100 / 100.0f;
    s_cfg[MCFG_STALL_MS] = CONFIG_RAINBOW_STALL_MS;
    s_cfg[MCFG_STALL_OUTPUT_PCT] = CONFIG_RAINBOW_STALL_OUTPUT_PCT;
    s_cfg[MCFG_STALL_MIN_SPEED_MM_S] = CONFIG_RAINBOW_STALL_MIN_SPEED_MM_S;
    s_cfg[MCFG_STALL_REST_MS] = CONFIG_RAINBOW_STALL_REST_MS;
    s_cfg[MCFG_HEAT_OUTPUT_PCT] = CONFIG_RAINBOW_HEAT_OUTPUT_PCT;
    s_cfg[MCFG_HEAT_BUDGET_MS] = CONFIG_RAINBOW_HEAT_BUDGET_MS;
    s_cfg[MCFG_HEAT_COOL_PCT] = CONFIG_RAINBOW_HEAT_COOL_PCT;
    s_cfg[MCFG_HEAT_LIMIT_PCT] = CONFIG_RAINBOW_HEAT_LIMIT_PCT;
    s_cfg[MCFG_LOCKOUT_CUTS] = CONFIG_RAINBOW_LOCKOUT_CUTS;
    s_cfg[MCFG_LOCKOUT_MS] = CONFIG_RAINBOW_LOCKOUT_MS;
    s_cfg[MCFG_MOTOR_MAX_MV] = CONFIG_RAINBOW_MOTOR_MAX_MV;
    s_cfg[MCFG_MAX_WHEEL_SPEED_MM_S] = CONFIG_RAINBOW_MAX_WHEEL_SPEED_MM_S;
    s_cfg[MCFG_WHEEL_CIRCUMFERENCE_UM] = CONFIG_RAINBOW_WHEEL_CIRCUMFERENCE_UM;
    s_cfg[MCFG_MECANUM_K_MM] = CONFIG_RAINBOW_MECANUM_K_MM;
    s_cfg[MCFG_LATERAL_SCALE_PCT] = CONFIG_RAINBOW_LATERAL_SCALE_PCT;
    s_cfg[MCFG_PWM_TEST_MODE] = 0;
    s_cfg[MCFG_WHEEL_ORDER] = 1234;
    s_cfg[MCFG_MECANUM_ROLLERS] = CONFIG_RAINBOW_MECANUM_ROLLERS;
    s_cfg[MCFG_MECANUM_HALF_WHEELBASE_MM] = CONFIG_RAINBOW_MECANUM_HALF_WHEELBASE_MM;
#ifdef CONFIG_RAINBOW_MECANUM
    s_cfg[MCFG_KINEMATICS] = 1;
#else
    s_cfg[MCFG_KINEMATICS] = 0;
#endif
    s_cfg[MCFG_HALF_TRACK_MM] = CONFIG_RAINBOW_HALF_TRACK_MM;
    apply_cfg();
    for (int i = 0; i < RAINBOW_NUM_WHEELS; i++) {
        pcnt_init_one(i);
        motor_init_one(i);
    }
    xTaskCreatePinnedToCore(motor_task, "motors", 4096, NULL, 10, NULL, 1);
}
