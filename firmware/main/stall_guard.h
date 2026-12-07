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

// Heat guard: limits a wheel that has spent too long near full power, turning or
// not. A wheel grinding through carpet at full power but still turning (2026-11-28)
// never trips the stall guard, yet heats the motor as much. Each PID period at or
// above high_output adds 1 to the wheel's heat, every other period takes `cool`
// off (so a sustained share of cool / (1 + cool) at high output never trips it).
// At `budget` the wheel is limited (the caller caps its output below high_output)
// until the heat is back to half the budget.
typedef struct {
    float high_output;  // |output| at or above this heats the wheel
    float budget;       // heat (periods at high output) that trips the limit
    float cool;         // heat removed per period below high_output
} heat_config_t;

typedef struct {
    float heat;
    bool limited;
} heat_guard_t;

// One PID period with the output the wheel got. Returns whether it is limited
// for the next period.
bool heat_guard_step(heat_guard_t *g, const heat_config_t *cfg, float output);
