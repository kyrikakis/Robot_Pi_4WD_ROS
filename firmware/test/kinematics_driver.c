// Runs the kinematics over stdin lines; first line: mecanum half_track k max_speed.
//   "r r1 r2 r3 r4 a"     sets the roller signs and half wheelbase
//   "w vx vy wz"          prints the four wheel speeds (M1..M4)
//   "b d1 d2 d3 d4"       prints dx dy dth for that wheel travel
#include <stdio.h>

#include "kinematics.h"

int main(void)
{
    int mecanum;
    kin_config_t cfg = {0};  // lat_scale 0: none
    float max_speed;
    if (scanf("%d %f %f %f", &mecanum, &cfg.half_track, &cfg.k, &max_speed) != 4) return 1;
    cfg.mecanum = mecanum != 0;
    kin_update(&cfg);
    char op;
    while (scanf(" %c", &op) == 1) {
        if (op == 'r') {
            if (scanf("%d %d %d %d %f", &cfg.roller[0], &cfg.roller[1], &cfg.roller[2], &cfg.roller[3],
                      &cfg.a) != 5)
                return 1;
            kin_update(&cfg);
        } else if (op == 'w') {
            float vx, vy, w, out[KIN_WHEELS];
            if (scanf("%f %f %f", &vx, &vy, &w) != 3) return 1;
            kin_wheels(&cfg, vx, vy, w, max_speed, out);
            printf("%.6f %.6f %.6f %.6f\n", out[0], out[1], out[2], out[3]);
        } else {
            double d[KIN_WHEELS], dx, dy, dth;
            if (scanf("%lf %lf %lf %lf", &d[0], &d[1], &d[2], &d[3]) != 4) return 1;
            kin_body(&cfg, d, &dx, &dy, &dth);
            printf("%.6f %.6f %.6f\n", dx, dy, dth);
        }
    }
    return 0;
}
