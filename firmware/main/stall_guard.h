// Stall guard: cuts a wheel that sits at (nearly) full power without turning.
//
// A stalled brushed motor at full power draws its stall current; the brushes and
// commutator wear fast. The 310 motors (0.4 kg cm rated, 65 mm wheels) were worn
// out that way by spins on carpet and stalled tests (2026-11-28/29). Pure logic,
// no ESP-IDF, so firmware/test can run it on the desktop.
#pragma once

#include <stdbool.h>

typedef struct {
    float high_output;  // |PID output| at or above this counts as full power
    int stall_periods;  // full power this many PID periods in a row is checked...
    int min_counts;     // ...and taken as a stall if the wheel moved fewer counts
    int rest_periods;   // a cut wheel rests this long, then may try again
} stall_config_t;

typedef struct {
    int periods;  // consecutive full-power periods in the current window
    float moved;  // encoder counts (absolute) in that window
    int rest;     // > 0: cut, periods left before a retry
    int sign;     // the target's direction when it was cut
} stall_guard_t;

// One PID period. Returns true when the wheel must get no power this period.
// A zero target or a reversed one resets the guard at once.
bool stall_guard_step(stall_guard_t *g, const stall_config_t *cfg, float target, float output,
                      float measured);
