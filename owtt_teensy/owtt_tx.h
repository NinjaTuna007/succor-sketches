#pragma once
// Transmitter: stored $G / $K payloads and the scheduled, timestamped $B.
#include "owtt_config.h"

void schedule_first_transmitter_after_config();
// True when the line was a $G / text $K, stored or refused with #E.
bool update_latest_gps_from_host(const char *line);
bool update_latest_telemetry_from_host(const char *line);
void update_latest_telemetry_from_bytes(const uint8_t *user, size_t un);
// A heard #B from listen_id starts this follower's countdown to its turn.
void maybe_schedule_round_robin_tx_from_modem_frame( const uint8_t *frame, size_t frame_len);
void execute_auto_tx_if_due();
// Called once per epoch (real or holdover) with the new epoch_count.
void radio_on_epoch(uint32_t epoch);
// $ZPAYLOADTTL and $ZTXWARN; false for any other line.
bool handle_tx_command(const char *line);
