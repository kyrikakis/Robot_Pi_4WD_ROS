#include "stall_guard.h"

#include <math.h>
#include <string.h>

bool stall_guard_step(stall_guard_t *g, const stall_config_t *cfg, float target, float output,
                      float measured)
{
    if (target == 0.0f) {
        memset(g, 0, sizeof(*g));
        return false;
    }
    int sign = target > 0.0f ? 1 : -1;
    if (g->rest > 0) {
        if (sign != g->sign) {  // a new command: the other way
            memset(g, 0, sizeof(*g));
        } else {
            g->rest--;
            return true;
        }
    }
    if (fabsf(output) < cfg->high_output) {
        g->periods = 0;
        g->moved = 0.0f;
        return false;
    }
    g->periods++;
    g->moved += fabsf(measured);
    if (g->periods < cfg->stall_periods) return false;
    bool stalled = g->moved < cfg->min_counts;
    g->periods = 0;
    g->moved = 0.0f;
    if (!stalled) return false;
    g->rest = cfg->rest_periods;
    g->sign = sign;
    return true;
}
