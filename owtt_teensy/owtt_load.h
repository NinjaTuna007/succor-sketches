#pragma once
// Bench load generator: periodic busy work that holds off the timing
// interrupts, to see how far a stamped edge moves under load. Compiled only
// with OWTT_BENCH_LOAD 1. Off at boot. Driven by $ZLOAD, $ZGPIOPRIO and
// $ZTICKHZ, routed here from owtt_host.cpp.
#include "owtt_config.h"

// Parse $ZLOAD / $ZGPIOPRIO / $ZTICKHZ; false if the line is none of them.
bool bench_load_command(const char *line);

// Polled software timer for LOAD_LOOP, and the #PPSDT lines.
void bench_load_service();

// Called from the PPS GPIO ISR (OWTT_BENCH_GPIO_CAPTURE 1) with its stamp;
// the interval to the previous edge goes out as #PPSDT from loop().
void bench_note_pps(uint32_t gpio_stamp);

// $ZTICKHZ: floor a PPS or receive-flag stamp to the bench tick grid (a
// no-op at the default 10 MHz). Called from loop() context only.
uint32_t bench_quantize_stamp(uint32_t stamp, bool is_pps);
