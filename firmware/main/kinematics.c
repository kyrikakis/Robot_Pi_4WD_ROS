#include "kinematics.h"

#include <math.h>

enum { LF = 0, LR = 1, RF = 2, RR = 3 };

static const int STANDARD[KIN_WHEELS] = {-1, 1, 1, -1};

// Row i of the wheel matrix: wheel_i = J[i][0] vx + J[i][1] vy + J[i][2] w.
static void rows(const kin_config_t *cfg, float J[KIN_WHEELS][3])
{
    bool set = false;
    for (int i = 0; i < KIN_WHEELS; i++) set |= cfg->roller[i] != 0;
    float a = cfg->a > 0.0f ? cfg->a : cfg->k / 2.0f;
    float b = cfg->k - a;
    const float x[KIN_WHEELS] = {a, -a, a, -a}, y[KIN_WHEELS] = {b, b, -b, -b};
    for (int i = 0; i < KIN_WHEELS; i++) {
        float r = set ? (float)cfg->roller[i] : (float)STANDARD[i];
        J[i][0] = 1.0f;
        J[i][1] = r;
        J[i][2] = -y[i] + r * x[i];
    }
}

void kin_update(kin_config_t *cfg)
{
    float J[KIN_WHEELS][3], M[3][3] = {{0}};
    rows(cfg, J);
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            for (int i = 0; i < KIN_WHEELS; i++) M[r][c] += J[i][r] * J[i][c];
    // inverse of the 3x3 J^T J (cofactors)
    float det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) -
                M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
                M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    if (fabsf(det) < 1e-12f) return;  // degenerate layout: keep the old inverse
    float I[3][3];
    I[0][0] = (M[1][1] * M[2][2] - M[1][2] * M[2][1]) / det;
    I[0][1] = (M[0][2] * M[2][1] - M[0][1] * M[2][2]) / det;
    I[0][2] = (M[0][1] * M[1][2] - M[0][2] * M[1][1]) / det;
    I[1][0] = (M[1][2] * M[2][0] - M[1][0] * M[2][2]) / det;
    I[1][1] = (M[0][0] * M[2][2] - M[0][2] * M[2][0]) / det;
    I[1][2] = (M[0][2] * M[1][0] - M[0][0] * M[1][2]) / det;
    I[2][0] = (M[1][0] * M[2][1] - M[1][1] * M[2][0]) / det;
    I[2][1] = (M[0][1] * M[2][0] - M[0][0] * M[2][1]) / det;
    I[2][2] = (M[0][0] * M[1][1] - M[0][1] * M[1][0]) / det;
    for (int r = 0; r < 3; r++)
        for (int i = 0; i < KIN_WHEELS; i++)
            cfg->inv[r][i] = I[r][0] * J[i][0] + I[r][1] * J[i][1] + I[r][2] * J[i][2];
}

void kin_wheels(const kin_config_t *cfg, float vx, float vy, float w, float max_speed,
                float wheel[KIN_WHEELS])
{
    if (cfg->mecanum) {
        if (cfg->lat_scale > 0.0f) vy /= cfg->lat_scale;
        float J[KIN_WHEELS][3];
        rows(cfg, J);
        for (int i = 0; i < KIN_WHEELS; i++) wheel[i] = J[i][0] * vx + J[i][1] * vy + J[i][2] * w;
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
        double out[3] = {0, 0, 0};
        for (int r = 0; r < 3; r++)
            for (int i = 0; i < KIN_WHEELS; i++) out[r] += cfg->inv[r][i] * d[i];
        *dx = out[0];
        *dy = out[1];
        if (cfg->lat_scale > 0.0f) *dy *= cfg->lat_scale;
        *dth = out[2];
    } else {
        double left = (d[LF] + d[LR]) / 2, right = (d[RF] + d[RR]) / 2;
        *dx = (left + right) / 2;
        *dy = 0.0;
        *dth = (right - left) / 2 / cfg->half_track;
    }
}
