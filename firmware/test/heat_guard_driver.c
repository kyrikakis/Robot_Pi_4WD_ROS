// Runs heat_guard_step over stdin lines "output"; prints 1 (limited) or 0 per line.
// First line: high_output budget cool.
#include <stdio.h>

#include "stall_guard.h"

int main(void)
{
    heat_config_t cfg;
    if (scanf("%f %f %f", &cfg.high_output, &cfg.budget, &cfg.cool) != 3) return 1;
    heat_guard_t g = {0};
    float output;
    while (scanf("%f", &output) == 1) printf("%d\n", heat_guard_step(&g, &cfg, output) ? 1 : 0);
    return 0;
}
