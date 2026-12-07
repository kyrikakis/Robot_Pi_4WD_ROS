// Body velocity <-> wheel speeds, for skid-steer or mecanum wheels.
//
// Wheels in the firmware's order: M1 left front, M2 left rear, M3 right front,
// M4 right rear. Pure logic, no ESP-IDF, so firmware/test can run it on the desktop.
//
// Skid-steer: left = vx - w * half_track, right = vx + w * half_track; vy is ignored.
// Mecanum (rollers in the usual X seen from above, so the robot strafes left when
// the left front and right rear wheels turn backward):
//   M1 (LF) = vx - vy - k w     M3 (RF) = vx + vy + k w
//   M2 (LR) = vx + vy - k w     M4 (RR) = vx - vy + k w
// with k = half wheelbase + half track. In general, for wheel i at (x_i, y_i)
// (front +a, left +b) with roller sign r_i (the usual X: -1 +1 +1 -1):
//   wheel_i = vx - y_i w + r_i (vy + x_i w)
// so wheels mounted on the wrong side (2026-12-07: the rear pair) are handled
// by their roller signs; the odometry is the least-squares inverse.
#pragma once

#include <stdbool.h>

#define KIN_WHEELS 4

typedef struct {
    bool mecanum;
    float half_track;  // skid-steer: effective half track (m)
    float k;           // mecanum: half wheelbase + half track (m)
    float a;           // mecanum: half wheelbase (m); half track = k - a
    int roller[KIN_WHEELS];  // mecanum: roller signs, all 0 = the usual X
    float inv[3][KIN_WHEELS];  // mecanum odometry: least-squares inverse (kin_update)
    float lat_scale;   // mecanum: body sideways travel per unit of wheel sideways travel
                       // (rollers slip; 1 = none, 0 counts as 1). Commands are divided
                       // by it, odometry multiplied.
} kin_config_t;

// Recompute the mecanum odometry inverse after changing k, a or roller.
void kin_update(kin_config_t *cfg);

// Wheel surface speeds (m/s) for a body command. When one would exceed max_speed,
// all four are scaled down together so the direction of travel is kept.
void kin_wheels(const kin_config_t *cfg, float vx, float vy, float w, float max_speed,
                float wheel[KIN_WHEELS]);

// Body motion from wheel travel d (m, per wheel, forward positive): forward dx and
// left dy (m) in the robot's frame, and turn dth (rad). dy is 0 on skid-steer.
void kin_body(const kin_config_t *cfg, const double d[KIN_WHEELS], double *dx, double *dy,
              double *dth);
