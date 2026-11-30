// $Y: the board's mode, its modem address, and the pending change while
// the modem confirms #A. Also the e-ink status that shows them.


#include "owtt_state.h"
#include "owtt_io.h"
#include "owtt_clock.h"
#include "owtt_gnss.h"
#include "owtt_mode.h"
#include "owtt_tx.h"
#include "owtt_rx.h"
#include "owtt_epd.h"


static void begin_pending_config( BridgeMode new_mode, const char new_own_id[4], const char new_listen_id[4], uint32_t new_period_pps, const char *original_cmd);
static void apply_pending_config();
static void abort_pending_config(const char *reason);
static bool parse_period_pps_strict(const char *p, uint32_t *out_period_pps);


static PendingConfig pending_cfg = {
  false, // active
  MODE_WIRE, // mode
  "000", // own_id
  "000", // listen_id
  1, // period_pps
  0, // deadline_ms
  {0} // original_cmd
};


// Last config outcome shown on the e-ink status page ("ok", abort reason, ...).
static char epd_cfg_line[20] = "ok";


bool config_pending()
{
  return pending_cfg.active;
}


static void begin_pending_config(
  BridgeMode new_mode,
  const char new_own_id[4],
  const char new_listen_id[4],
  uint32_t new_period_pps,
  const char *original_cmd)
{
  pending_cfg.active = true;
  pending_cfg.mode = new_mode;

  copy_id3(pending_cfg.own_id, new_own_id);
  copy_id3(pending_cfg.listen_id, new_listen_id);

  pending_cfg.period_pps = new_period_pps;
  pending_cfg.deadline_ms = millis() + CONFIG_ADDR_TIMEOUT_MS;

  if (original_cmd == NULL) {
    original_cmd = "";
  }

  strncpy(pending_cfg.original_cmd, original_cmd, sizeof(pending_cfg.original_cmd) - 1);
  pending_cfg.original_cmd[sizeof(pending_cfg.original_cmd) - 1] = '\0';

  strncpy(epd_cfg_line, "pending", sizeof(epd_cfg_line) - 1);
  epd_cfg_line[sizeof(epd_cfg_line) - 1] = '\0';

  // Freeze automatic transmission while the modem address is being confirmed.
  tx_auto_due = false;

  modem_set_address(pending_cfg.own_id);
}


static void apply_pending_config()
{
  cfg.mode = pending_cfg.mode;

  copy_id3(cfg.own_id, pending_cfg.own_id);
  copy_id3(cfg.listen_id, pending_cfg.listen_id);

  cfg.period_pps = pending_cfg.period_pps;

  cfg.tx_scheduled = false;
  tx_auto_due = false;
  pending_delta_valid = false;

  pending_cfg.active = false;

  strncpy(epd_cfg_line, "ok", sizeof(epd_cfg_line) - 1);
  epd_cfg_line[sizeof(epd_cfg_line) - 1] = '\0';

  schedule_first_transmitter_after_config();

#if ENABLE_USB_DEBUG
  Serial.print("CONFIG APPLIED: own_id=");
  Serial.print(cfg.own_id);
  Serial.print(", mode=");
  Serial.print(mode_to_char(cfg.mode));
  Serial.print(", listen_id=");
  Serial.print(cfg.listen_id);
  Serial.print(", period_pps=");
  Serial.println(cfg.period_pps);
#endif

  host_send_config_ok();
  if (cfg.mode == MODE_RECEIVER) {
    emit_owtt_csv_header();
  }
}


static void abort_pending_config(const char *reason)
{
  if (reason == NULL) {
    reason = "UNKNOWN";
  }

  strncpy(epd_cfg_line, reason, sizeof(epd_cfg_line) - 1);
  epd_cfg_line[sizeof(epd_cfg_line) - 1] = '\0';

  host_send_config_error(pending_cfg.original_cmd, reason);
  pending_cfg.active = false;
  tx_auto_due = false;
}


static bool parse_period_pps_strict(const char *p, uint32_t *out_period_pps)
{
  if (p == NULL || out_period_pps == NULL || p[0] == '\0') {
    return false;
  }

  uint32_t value = 0;
  bool saw_digit = false;

  while (isdigit((unsigned char)*p)) {
    saw_digit = true;
    value = value * 10 + (uint32_t)(*p - '0');
    p++;
  }

  if (!saw_digit || value == 0 || value > 3600) {
    return false;
  }

  // Accept:
  //   1s
  //   4s
  //   9s
  //   1
  //   4
  //
  // The unit is PPS ticks. With 1 Hz PPS, 1 tick = 1 second.
  if (*p == 's' || *p == 'S') {
    p++;
  }

  if (*p != '\0') {
    return false;
  }

  *out_period_pps = value;
  return true;
}


bool handle_config_command(char *line)
{
  if (!starts_with(line, "$Y")) {
    return false;
  }

  if (pending_cfg.active) {
    host_send_config_error(line, "BUSY");
    return true;
  }

  // Strict format:
  //
  //   $Y<own_id><mode><args>
  //
  // Examples:
  //   $Y007W
  //   $Y101R
  //   $Y008T0001s
  //   $Y042T0074s
  // if transmitter mode is expected to be T<listen_id><period>, means that this transmitter only transmits 1 period after the modem with <listen_id> has transmitted

  const char *p = line + 2;

  char new_own_id[4];

  if (!parse_id3_u8(p, new_own_id)) {
    host_send_config_error(line, "BAD_OWN_ID");
    return true;
  }

  char mode = p[3];
  const char *args = p + 4;

  if (mode == 'W' || mode == 'w') {
    if (*args != '\0') {
      host_send_config_error(line, "BAD_EXTRA");
      return true;
    }

    begin_pending_config(
      MODE_WIRE,
      new_own_id,
      "000",
      1,
      line
    );

#if ENABLE_USB_DEBUG
    Serial.print("CONFIG PENDING: WIRE, own_id=");
    Serial.println(new_own_id);
#endif

    return true;
  }

  if (mode == 'R' || mode == 'r') {
    if (*args != '\0') {
      host_send_config_error(line, "BAD_ARGS");
      return true;
    }

    begin_pending_config(
      MODE_RECEIVER,
      new_own_id,
      "000",
      1,
      line
    );

#if ENABLE_USB_DEBUG
    Serial.print("CONFIG PENDING: RECEIVER, own_id=");
    Serial.println(new_own_id);
#endif

    return true;
  }

  if (mode == 'T' || mode == 't') {
    char new_listen_id[4];
    uint32_t new_period_pps = 1;

    if (!parse_id3_u8(args, new_listen_id)) {
      host_send_config_error(line, "BAD_LISTEN_ID");
      return true;
    }

    if (!parse_period_pps_strict(args + 3, &new_period_pps)) {
      host_send_config_error(line, "BAD_PERIOD");
      return true;
    }

    begin_pending_config(
      MODE_TRANSMITTER,
      new_own_id,
      new_listen_id,
      new_period_pps,
      line
    );

#if ENABLE_USB_DEBUG
    Serial.print("CONFIG PENDING: TRANSMITTER, own_id=");
    Serial.print(new_own_id);
    Serial.print(", listen_id=");
    Serial.print(new_listen_id);
    Serial.print(", period_pps=");
    Serial.println(new_period_pps);
#endif

    return true;
  }

  host_send_config_error(line, "BAD_MODE");
  return true;
}


bool handle_pending_config_modem_line(const char *line)
{
  if (!pending_cfg.active) {
    return false;
  }

  if (line == NULL) {
    return false;
  }

  char expected[8];
  snprintf(expected, sizeof(expected), "#A%s", pending_cfg.own_id);

  // Exact match only. Avoid accidentally accepting a status line like:
  // #A007V21996...
  if (strcmp(line, expected) == 0) {
    apply_pending_config();
    return true;
  }

  if (strcmp(line, "E") == 0) {
    abort_pending_config("ADDRESS_REJECTED");
    return true;
  }

  // Still waiting for #A / E — do not consume unrelated modem traffic
  // (especially #B/#U), or OWTT ranging goes silent for the whole timeout.
  return false;
}


void check_pending_config_timeout()
{
  if (!pending_cfg.active) {
    return;
  }

  if ((int32_t)(millis() - pending_cfg.deadline_ms) >= 0) {
    abort_pending_config("ADDR_TIMEOUT");
  }
}


void sync_owtt_epd_status()
{
  OwttEpdStatus s = {};
  s.mode_char = mode_to_char(cfg.mode);
  copy_id3(s.own_id, cfg.own_id);
  s.timing_char = timing_mode_code(timing_mode);
  s.holdover_age_s = holdover_age_s;
  s.gnss_fresh = gnss_utc_is_fresh();
  s.gps_valid = latest_gps_valid;
  s.telem_valid = latest_telem_valid;
  s.cfg_pending = pending_cfg.active;
  strncpy(s.cfg_line, epd_cfg_line, sizeof(s.cfg_line) - 1);
  s.cfg_line[sizeof(s.cfg_line) - 1] = '\0';
  owtt_epd_set_status(s);
}
