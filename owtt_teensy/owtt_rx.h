#pragma once
// Modem port, every mode: forwards each modem frame to the host, hands #A / E
// to a pending $Y (owtt_mode), a heard #B to the round-robin (owtt_tx), and in
// receiver mode adds #I / #OWTT.
#include "owtt_config.h"

void emit_owtt_csv_header();
void handle_modem_frame(const uint8_t *frame, size_t n);
