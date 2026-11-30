#pragma once
// $Y: mode, modem address, and the change pending until the modem says #A.
#include "owtt_config.h"

// True while a $Y waits for the modem's #A: host commands get BUSY and the
// scheduled broadcast is held.
bool config_pending();
bool handle_config_command(char *line);
// True when the modem line settled the pending $Y (#A<id> or E).
bool handle_pending_config_modem_line(const char *line);
void check_pending_config_timeout();
void sync_owtt_epd_status();
