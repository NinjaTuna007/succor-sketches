// Transmitter side: the stored $G / $K payloads, the timestamp envelope, and
// the scheduled $B, first-leader or round-robin.


#include "owtt_state.h"
#include "owtt_io.h"
#include "owtt_clock.h"
#include "owtt_tx.h"
#include "owtt_mode.h"
#include "owtt_epd.h"


static const char *tx_warning_name(TxWarningReason reason);
static void maybe_emit_tx_warning(TxWarningReason reason);
static bool send_timestamped_broadcast( const uint8_t *application_payload, size_t app_len);
static bool send_latest_gps_broadcast();
static bool send_latest_telemetry_broadcast();
static bool extract_source_id_from_modem_line(const char *line, char *src_id);


// Latest GPS payload stored on transmitter.
// Payload is stored as raw "<lat>,<lon>", without "$G".
static char latest_gps[GPS_MAX + 1] = {0};


// Latest telemetry payload stored on transmitter.
// Opaque host bytes (DCCL Pose, BeaconTelemetry, …) with no Teensy prefix.
// The Teensy never parses them. When valid, telemetry takes precedence over
// GPS for the scheduled broadcast. payload_valid_epochs controls expiry;
// zero means the stored frame remains valid indefinitely for long experiments.
static char latest_telem[GPS_MAX + 1] = {0};


// Payload lifetime in timing epochs. A value of 0 means the last valid GPS or
// telemetry payload remains valid indefinitely. Default is 1 epoch (~1 s with
// PPS) so a dead host / silent $G stream cannot keep a stale position on the
// air. Override at runtime with $ZPAYLOADTTL=<epochs> (ROS leader sets this).
static uint32_t payload_valid_epochs = 1;

static size_t latest_gps_len = 0;
static uint32_t latest_gps_epoch_count = 0;
static size_t latest_telem_len = 0;
static uint32_t latest_telem_epoch_count = 0;
static TxWarningReason tx_last_warning = TX_WARN_NONE;


// Experiment transmission metadata and output policy.
static uint16_t tx_sequence = 0;

// UTC second the first leader last keyed on, so one second is keyed once.
static int64_t leader_keyed_utc_second = 0;
static bool leader_keyed_valid = false;

static bool tx_warning_enabled = false;


void schedule_first_transmitter_after_config()
{
  cfg.tx_scheduled = false;

  if (cfg.mode != MODE_TRANSMITTER) {
    return;
  }

  if (!is_first_transmitter()) {
    return;
  }

  // radio_on_epoch keys the first leader on the UTC seconds where
  // second % period_pps == 0; a new $Y forgets the last keyed second.
  cfg.tx_scheduled = true;
  leader_keyed_valid = false;
}


// #E,<G|K>,<reason>: a $G or $K the board did not store. The host must hear
// it, or it keeps believing its payload is on air.
static void host_send_payload_error(char command, const char *reason)
{
  char msg[32];
  snprintf(msg, sizeof(msg), "#E,%c,%s", command, reason);
  host_send_line(msg);
}


// True when the line was a $G, stored or refused; false for anything else.
bool update_latest_gps_from_host(const char *line)
{
  if (!starts_with(line, "$G")) {
    return false;
  }

  // $G is a board command in every mode, never modem traffic, and only a
  // transmitter has a broadcast to put it in.
  if (cfg.mode != MODE_TRANSMITTER) {
    host_send_payload_error('G', "NOT_T");
    return true;
  }

  const char *gps = line + 2;

  if (!looks_like_gps_coords(gps)) {
    host_send_payload_error('G', "BAD_COORDS");
    return true;
  }

  size_t n = strlen(gps);
  if (n < PAYLOAD_MIN || n > GPS_MAX) {
    host_send_payload_error('G', "BAD_LEN");
    return true;
  }

  memcpy(latest_gps, gps, n);
  latest_gps[n] = '\0';
  latest_gps_len = n;

  latest_gps_epoch_count = epoch_count;
  latest_gps_valid = true;
  tx_last_warning = TX_WARN_NONE;

#if ENABLE_USB_DEBUG
  Serial.print("GPS updated: ");
  Serial.println(latest_gps);
#endif

  return true;
}


static const char *tx_warning_name(TxWarningReason reason)
{
  switch (reason) {
    case TX_WARN_NO_PAYLOAD:
      return "NO_PAYLOAD";
    case TX_WARN_NO_UTC:
      return "NO_UTC";
    case TX_WARN_PAYLOAD_TOO_LONG:
      return "PAYLOAD_TOO_LONG";
    case TX_WARN_NONE:
    default:
      return "NONE";
  }
}


static void maybe_emit_tx_warning(TxWarningReason reason)
{
  if (reason == TX_WARN_NONE) {
    tx_last_warning = TX_WARN_NONE;
    return;
  }

  if (!tx_warning_enabled || tx_last_warning == reason) {
    tx_last_warning = reason;
    return;
  }

  tx_last_warning = reason;
  char msg[64];
  snprintf(msg, sizeof(msg), "#TXWARN,%s", tx_warning_name(reason));
  host_send_line(msg);
}


// Timestamp envelope carried acoustically:
//   T<ss>|<seq:hex>|<P/H/W>[|<holdover:hex>]|<application payload>
//
// Examples:
//   T04|003A|P|59.351034,18.068089          (PPS-locked, no holdover field)
//   T04|003A|H|0000000B|59.351034,18.068089 (holdover, 11 s)
//
// ss is the transmit UTC time-of-minute (seconds, 0-59); broadcasts are
// epoch/PPS-aligned so the sub-second fraction is always ~0 and is omitted.
// The receiver reconstructs the full absolute time with its own UTC clock
// (see resolve_tx_time_us). holdover is emitted only when non-zero (i.e. the
// transmitter is free-running); a locked transmitter omits the field.
static bool send_timestamped_broadcast(
  const uint8_t *application_payload, size_t app_len)
{
  if (application_payload == NULL || app_len < 1) {
    return false;
  }

  uint64_t tx_time_us = 0;
  int64_t tx_epoch_second = 0;
  uint32_t tx_fraction_us = 0;

  if (!utc_timestamp_for_counter(
        OCXO_counter_tick(),
        &tx_time_us,
        &tx_epoch_second,
        &tx_fraction_us)) {
    maybe_emit_tx_warning(TX_WARN_NO_UTC);
    return false;
  }

  (void)tx_time_us;
  (void)tx_fraction_us;

  const int ss = (int)((tx_epoch_second % 60LL + 60LL) % 60LL);
  const char mode = timing_mode_code(timing_mode);

  char header[40];
  int header_len;
  if (holdover_age_s != 0) {
    header_len = snprintf(
      header,
      sizeof(header),
      "T%02d|%04X|%c|%08lX|",
      ss,
      (unsigned int)tx_sequence,
      mode,
      (unsigned long)holdover_age_s
    );
  } else {
    header_len = snprintf(
      header,
      sizeof(header),
      "T%02d|%04X|%c|",
      ss,
      (unsigned int)tx_sequence,
      mode
    );
  }

  if (header_len < 1 ||
      app_len < 1 ||
      (size_t)header_len + app_len > MODEM_PAYLOAD_MAX) {
    maybe_emit_tx_warning(TX_WARN_PAYLOAD_TOO_LONG);
    return false;
  }

  uint8_t payload[MODEM_PAYLOAD_MAX];
  memcpy(payload, header, (size_t)header_len);
  memcpy(payload + header_len, application_payload, app_len);
  const size_t payload_len = (size_t)header_len + app_len;

  uint8_t cmd[4 + MODEM_PAYLOAD_MAX];
  const int cmd_hdr = snprintf((char *)cmd, 5, "$B%02u", (unsigned int)payload_len);
  if (cmd_hdr != 4) {
    maybe_emit_tx_warning(TX_WARN_PAYLOAD_TOO_LONG);
    return false;
  }
  memcpy(cmd + 4, payload, payload_len);

  modem_send_bytes(cmd, 4 + payload_len);
  tx_sequence++;
  maybe_emit_tx_warning(TX_WARN_NONE);
  return true;
}


static bool send_latest_gps_broadcast()
{
  if (cfg.mode != MODE_TRANSMITTER ||
      !latest_gps_valid ||
      latest_gps_len < PAYLOAD_MIN) {
    return false;
  }

  return send_timestamped_broadcast(
    (const uint8_t *)latest_gps, latest_gps_len);
}


// Text $K<payload> (no length prefix): the payload is the rest of the line.
// True when the line was a $K, stored or refused.
bool update_latest_telemetry_from_host(const char *line)
{
  if (!starts_with(line, "$K")) {
    return false;
  }
  update_latest_telemetry_from_bytes(
    (const uint8_t *)line + 2,
    strlen(line + 2));
  return true;
}


// Store a $K payload, text or length-prefixed, as-is for the next broadcast,
// or tell the host why not. $K is a board command in every mode: it never
// goes to the modem.
void update_latest_telemetry_from_bytes(const uint8_t *user, size_t un)
{
  if (cfg.mode != MODE_TRANSMITTER) {
    host_send_payload_error('K', "NOT_T");
    return;
  }
  if (un < PAYLOAD_MIN) {
    host_send_payload_error('K', "TOO_SHORT");
    return;
  }
  if (un > GPS_MAX) {
    host_send_payload_error('K', "TOO_LONG");
    return;
  }

  memcpy(latest_telem, user, un);
  latest_telem[un] = 0;
  latest_telem_len = un;

  latest_telem_epoch_count = epoch_count;
  latest_telem_valid = true;
  tx_last_warning = TX_WARN_NONE;
}


static bool send_latest_telemetry_broadcast()
{
  if (cfg.mode != MODE_TRANSMITTER ||
      !latest_telem_valid ||
      latest_telem_len < PAYLOAD_MIN) {
    return false;
  }

  return send_timestamped_broadcast(
    (const uint8_t *)latest_telem, latest_telem_len);
}


static bool extract_source_id_from_modem_line(const char *line, char *src_id)
{
  if (line == NULL || src_id == NULL) {
    return false;
  }

  // Broadcast receive:
  //   #B<aaa><yy><data>...
  //
  // Frame beacon:
  //   #F<aaa>...
  if (line[0] == '#' && (line[1] == 'B' || line[1] == 'F')) {
    if (valid_3_digit_id(line + 2)) {
      src_id[0] = line[2];
      src_id[1] = line[3];
      src_id[2] = line[4];
      src_id[3] = '\0';
      return true;
    }
  }

  return false;
}


void maybe_schedule_round_robin_tx_from_modem_frame(
  const uint8_t *frame, size_t frame_len)
{
  if (cfg.mode != MODE_TRANSMITTER) {
    return;
  }

  if (is_first_transmitter()) {
    return;
  }

  if (frame == NULL || frame_len < 5) {
    return;
  }

  char src_id[4];
  if (!extract_source_id_from_modem_line((const char *)frame, src_id)) {
    return;
  }

  if (!same_id3(src_id, cfg.listen_id)) {
    return;
  }

  // Heard the predecessor leader.
  // Schedule own broadcast after configured PPS delay.
  cfg.next_tx_epoch_count = epoch_count + cfg.period_pps;
  cfg.tx_scheduled = true;

#if ENABLE_USB_DEBUG
  Serial.print("ROUND_ROBIN: heard ");
  Serial.print(src_id);
  Serial.print(", scheduled TX at epoch_count=");
  Serial.println(cfg.next_tx_epoch_count);
#endif
}


void execute_auto_tx_if_due()
{
  if (!tx_auto_due) {
    return;
  }

  tx_auto_due = false;

  if (config_pending()) {
    return;
  }

  if (cfg.mode != MODE_TRANSMITTER) {
    return;
  }

  // Telemetry takes precedence: if the host has pushed a fresh telemetry
  // frame, broadcast that (it can itself carry position). Otherwise fall back
  // to the legacy GPS-only broadcast.
  if (send_latest_telemetry_broadcast()) {
    return;
  }

  if (send_latest_gps_broadcast()) {
    return;
  }

  if (!latest_telem_valid && !latest_gps_valid) {
    maybe_emit_tx_warning(TX_WARN_NO_PAYLOAD);
  }
}


// Once per epoch, real or holdover, from the epoch handler: expire a stale
// payload and mark this epoch's broadcast due. The broadcast itself goes out
// from loop() after host commands (execute_auto_tx_if_due).
void radio_on_epoch(uint32_t epoch)
{
  if (payload_valid_epochs != 0 &&
      latest_gps_valid &&
      (uint32_t)(epoch - latest_gps_epoch_count) > payload_valid_epochs) {
    latest_gps_valid = false;
    latest_gps_len = 0;
    tx_last_warning = TX_WARN_NONE;
    // Host $G/$K went stale — paint red "HOST SILENT" without waiting the e-ink gate.
    owtt_epd_request_immediate();
  }

  if (payload_valid_epochs != 0 &&
      latest_telem_valid &&
      (uint32_t)(epoch - latest_telem_epoch_count) > payload_valid_epochs) {
    latest_telem_valid = false;
    latest_telem_len = 0;
    tx_last_warning = TX_WARN_NONE;
    // Host $G/$K went stale — paint red "HOST SILENT" without waiting the e-ink gate.
    owtt_epd_request_immediate();
  }

  if (cfg.mode != MODE_TRANSMITTER || !cfg.tx_scheduled) {
    return;
  }

  if (is_first_transmitter()) {
    // The first leader keys only on UTC seconds that are a multiple of
    // period_pps, so every host can tell from the clock alone when the
    // leader's modem is busy (it is deaf for about 0.5 s after each
    // broadcast). Without UTC it does not broadcast at all: an unstamped $B
    // is useless, so it only warns, once a period as the old count did. A
    // slot skipped because a stall advanced
    // several epochs at once is dropped, not sent late: a late key would
    // land outside the window the hosts keep clear. The same UTC second can
    // come round twice (a holdover-to-PPS relock re-runs the epoch, a
    // REBIND can step back), so a second is keyed at most once.
    const bool already_keyed =
      leader_keyed_valid &&
      current_epoch_utc_second == leader_keyed_utc_second;
    if (!current_epoch_utc_valid) {
      if (epoch % cfg.period_pps == 0) {
        maybe_emit_tx_warning(TX_WARN_NO_UTC);
      }
    } else if (current_epoch_utc_second % (int64_t)cfg.period_pps == 0 &&
               !already_keyed) {
      tx_auto_due = true;
      leader_keyed_utc_second = current_epoch_utc_second;
      leader_keyed_valid = true;
    }
  } else if ((int32_t)(epoch - cfg.next_tx_epoch_count) >= 0) {
    // A round-robin follower counts: period_pps epochs after the epoch in
    // which it heard its predecessor's #B, then waits to hear it again
    // (maybe_schedule_round_robin_tx_from_modem_frame).
    tx_auto_due = true;
    cfg.tx_scheduled = false;
  }
}


// $ZPAYLOADTTL and $ZTXWARN; false for any other line.
bool handle_tx_command(const char *line)
{
  if (strcmp(line, "$ZPAYLOADTTL?") == 0) {
    char msg[64];
    snprintf(
      msg,
      sizeof(msg),
      "#PAYLOADTTL,%lu",
      (unsigned long)payload_valid_epochs
    );
    host_send_line(msg);
    return true;
  }

  static const char ttl_prefix[] = "$ZPAYLOADTTL=";
  if (starts_with(line, ttl_prefix)) {
    const char *value_text = line + strlen(ttl_prefix);
    char *end = NULL;
    const unsigned long requested = strtoul(value_text, &end, 10);
    if (value_text[0] == '\0' || end == NULL || *end != '\0') {
      host_send_line("#PAYLOADTTL,ERROR");
      return true;
    }

    payload_valid_epochs = (uint32_t)requested;
    latest_gps_epoch_count = epoch_count;
    latest_telem_epoch_count = epoch_count;
    char msg[64];
    snprintf(msg, sizeof(msg), "#PAYLOADTTL,%lu", requested);
    host_send_line(msg);
    return true;
  }

  if (strcmp(line, "$ZTXWARN?") == 0) {
    host_send_line(tx_warning_enabled ? "#TXWARN,ON" : "#TXWARN,OFF");
    return true;
  }

  if (strcmp(line, "$ZTXWARN=1") == 0) {
    tx_warning_enabled = true;
    tx_last_warning = TX_WARN_NONE;
    host_send_line("#TXWARN,ON");
    return true;
  }

  if (strcmp(line, "$ZTXWARN=0") == 0) {
    tx_warning_enabled = false;
    tx_last_warning = TX_WARN_NONE;
    host_send_line("#TXWARN,OFF");
    return true;
  }

  return false;
}
