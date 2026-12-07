// Rainbow ESP32-S3 firmware: the modules and their interfaces.
//
// Pin map of the Yahboom MicroROS board (ESP32-S3, 4 MB flash):
//   motors M1..M4 PWM A/B   4/5, 15/16, 9/10, 13/14   (M1, M2 left; M3, M4 right)
//   encoders H1..H4 A/B     6/7, 47/48, 11/12, 1/2
//   servos S1 (pan), S2     8, 21
//   buzzer                  46 (active high)
//   battery                 GPIO3 (ADC1 ch2), divider x4.03
//   IMU ICM-42670-P (I2C)   SCL 39, SDA 40
//   lidar MS200 (UART1)     TX 17, RX 18, 230400 baud
//   micro-ROS (UART0)       TX 43, RX 44 -> CP2102 -> Pi
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "kinematics.h"

#define RAINBOW_NUM_WHEELS 4

// Motors: wheel speed PID at 100 Hz on core 1.
void motors_init(void);
// Body command: vx forward and vy left in m/s (vy ignored on skid-steer), w turn
// rate in rad/s.
void motors_command(float vx, float vy, float w);
// Zero all wheel targets (agent lost, command timeout).
void motors_stop(void);
// Encoder counts since boot, per logical wheel (LF, LR, RF, RR: see wheel_order),
// forward positive.
void motors_get_counts(int64_t counts[RAINBOW_NUM_WHEELS]);
// Metres of travel per encoder count.
float motors_metres_per_count(void);
// The kinematics (skid-steer or mecanum), shared with the odometry.
const kin_config_t *motors_kinematics(void);
// PID gains (on encoder counts per 10 ms -> PWM ticks) and feedforward (ticks
// per count/10 ms of target), live-tunable through parameters; boot values are
// the build options.
typedef enum { MOTOR_GAIN_KP, MOTOR_GAIN_KI, MOTOR_GAIN_KD, MOTOR_GAIN_KF, MOTOR_NUM_GAINS } motor_gain_t;
float motors_get_gain(motor_gain_t g);
void motors_set_gain(motor_gain_t g, float value);
// Diagnostics: each wheel's last PID output (PWM ticks before the dead zone,
// signed) and target (encoder counts per 10 ms); true while any target is non-zero.
// Test: drive the wheels at a fixed duty, -100..100 % (bypasses cmd_vel and the
// PID; capped by motor_max_mv and the heat guard, cut by the stall guard), for
// PWM_TEST_S at most; 0 stops it. Which wheels and which way: pwm_test_mode.
#define PWM_TEST_S 15
void motors_pwm_test(int percent);
bool motors_get_debug(int16_t output[RAINBOW_NUM_WHEELS], float target[RAINBOW_NUM_WHEELS]);
// Live configuration (parameters on YB_Car_Node; boot values are the build options).
typedef enum {
    MCFG_STALL_MS, MCFG_STALL_OUTPUT_PCT, MCFG_STALL_MIN_SPEED_MM_S, MCFG_STALL_REST_MS,
    MCFG_HEAT_OUTPUT_PCT, MCFG_HEAT_BUDGET_MS, MCFG_HEAT_COOL_PCT, MCFG_HEAT_LIMIT_PCT,
    MCFG_LOCKOUT_CUTS, MCFG_LOCKOUT_MS, MCFG_MOTOR_MAX_MV, MCFG_MAX_WHEEL_SPEED_MM_S,
    MCFG_WHEEL_CIRCUMFERENCE_UM, MCFG_MECANUM_K_MM, MCFG_LATERAL_SCALE_PCT, MCFG_PWM_TEST_MODE,
    MCFG_WHEEL_ORDER, MCFG_MECANUM_ROLLERS, MCFG_MECANUM_HALF_WHEELBASE_MM, MCFG_KINEMATICS,
    MCFG_HALF_TRACK_MM,
    MOTOR_NUM_CFG
} motor_cfg_t;
typedef struct {
    const char *name;
    int min, max;
} motor_cfg_info_t;
const motor_cfg_info_t *motors_cfg_info(motor_cfg_t c);
int motors_get_cfg(motor_cfg_t c);
bool motors_set_cfg(motor_cfg_t c, int value);  // false: out of range
// Guards: each wheel's heat in % of the budget (negative while limited), whether
// the lockout holds the motors now, and how many lockouts since boot.
void motors_get_guards(int32_t heat_pct[RAINBOW_NUM_WHEELS], bool *locked, uint32_t *lockouts);
// Load since boot, per wheel: time powered (or cut by the stall guard), time at
// or above the stall guard's high output (RAINBOW_STALL_OUTPUT_PCT, "full power"),
// time cut by the stall guard, and the number of cuts.
typedef struct {
    uint32_t driven_ms, full_ms, cut_ms, cuts;
} motor_load_t;
void motors_get_load(motor_load_t load[RAINBOW_NUM_WHEELS]);

// Lidar (MS200): 360 one-degree bins, refreshed once per revolution.
#define LIDAR_POINTS 360
#define LIDAR_MIN_HZ 5
#define LIDAR_MAX_HZ 15
typedef enum { LIDAR_BUSY = 0, LIDAR_OK, LIDAR_FAILED } lidar_result_t;
void lidar_init(void);
// Copies the last full revolution if a new one is ready since the last call;
// period_s is that revolution's duration (0 if unknown).
bool lidar_take_revolution(uint16_t distance_mm[LIDAR_POINTS], uint8_t intensity[LIDAR_POINTS],
                           float *period_s);
// Commands run in the background; each returns a ticket (0: another command is
// still running, or out of range) to poll with lidar_command_result().
// Enable: run / standby (no ranging, no data). Speed: 5..15 Hz.
uint32_t lidar_command_enable(bool on);
uint32_t lidar_command_speed(int hz);
lidar_result_t lidar_command_result(uint32_t ticket);
// Rotation reported by the sensor, Hz (0 while it sends nothing).
float lidar_rotation_hz(void);

// IMU (ICM-42670-P): raw axes of the chip, SI units.
bool imu_init(void);
bool imu_read(float accel_ms2[3], float gyro_rads[3]);

// Servos: angles in degrees, S1 [-90, 90], S2 [-90, 20]. No pulse until the first command.
typedef enum { SERVO_S1 = 0, SERVO_S2 = 1 } servo_id_t;
void servos_init(void);
// Jump to the angle (servo_s1 / servo_s2), cancelling any move.
void servos_set(servo_id_t servo, int angle_deg);
// Move both servos (index SERVO_S1, SERVO_S2) with limited speed (deg/s) and
// acceleration (deg/s^2), blending from the current motion; <= 0 jumps.
void servos_goal(const float angle_deg[2], const float speed[2], const float accel[2]);

// Buzzer: 0 off, 1 on until told otherwise, >= 10 on for that many ms.
void beep_init(void);
void beep_command(uint16_t value);

// Battery voltage (V), averaged.
void battery_init(void);
float battery_volts(void);

// micro-ROS over UART0.
void transport_init(void);
void uros_task(void *arg);
