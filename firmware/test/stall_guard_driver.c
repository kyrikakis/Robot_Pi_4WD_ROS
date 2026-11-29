// Runs stall_guard_step over stdin lines "target output measured"; prints 1 (cut) or 0 per line.
// First line: high_output stall_periods min_counts rest_periods.
#include <stdio.h>

#include "stall_guard.h"

int main(void)
{
    stall_config_t cfg;
    if (scanf("%f %d %d %d", &cfg.high_output, &cfg.stall_periods, &cfg.min_counts, &cfg.rest_periods) != 4)
        return 1;
    stall_guard_t g = {0};
    float target, output, measured;
    while (scanf("%f %f %f", &target, &output, &measured) == 3) {
        printf("%d\n", stall_guard_step(&g, &cfg, target, output, measured) ? 1 : 0);
    }
    return 0;
}
