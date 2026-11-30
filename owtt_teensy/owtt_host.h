#pragma once
// Host port: each record goes to the board command that owns it, else to the modem.
#include "owtt_config.h"

void handle_host_frame(const uint8_t *frame, size_t n);
