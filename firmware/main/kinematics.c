#include "kinematics.h"

#include <math.h>

enum { LF = 0, LR = 1, RF = 2, RR = 3 };

void kin_wheels(const kin_config_t *cfg, float vx, float vy, float w, float max_speed,
                float wheel[KIN_WHEELS])
{
    if (cfg->mecanum) {
        if (cfg->lat_scale > 0.0f) vy /= cfg->lat_scale;
        float turn = w * cfg->k;
        wheel[LF] = vx - vy - turn;
        wheel[LR] = vx + vy - turn;
        wheel[RF] = vx + vy + turn;
        wheel[RR] = vx - vy + turn;
    } else {
        float turn = w * cfg->half_track;
        wheel[LF] = wheel[LR] = vx - turn;
        wheel[RF] = wheel[RR] = vx + turn;
    }
    float peak = 0.0f;
    for (int i = 0; i < KIN_WHEELS; i++) {
        if (fabsf(wheel[i]) > peak) peak = fabsf(wheel[i]);
    }
    if (peak > max_speed && peak > 0.0f) {
        float scale = max_speed / peak;
        for (int i = 0; i < KIN_WHEELS; i++) wheel[i] *= scale;
    }
}

void kin_body(const kin_config_t *cfg, const double d[KIN_WHEELS], double *dx, double *dy,
              double *dth)
{
    if (cfg->mecanum) {
        *dx = (d[LF] + d[LR] + d[RF] + d[RR]) / 4;
        *dy = (-d[LF] + d[LR] + d[RF] - d[RR]) / 4;
        if (cfg->lat_scale > 0.0f) *dy *= cfg->lat_scale;
        *dth = (-d[LF] - d[LR] + d[RF] + d[RR]) / (4 * cfg->k);
    } else {
        double left = (d[LF] + d[LR]) / 2, right = (d[RF] + d[RR]) / 2;
        *dx = (left + right) / 2;
        *dy = 0.0;
        *dth = (right - left) / 2 / cfg->half_track;
    }
}
