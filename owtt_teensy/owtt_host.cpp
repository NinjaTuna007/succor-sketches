// Host port: one record from the host goes to the board command that owns
// it ($Y $G $K $Z) or, failing that, to the modem.


#include "owtt_state.h"
#include "owtt_io.h"
#include "owtt_clock.h"
#include "owtt_gnss.h"
#include "owtt_frame.h"
#include "owtt_host.h"
#include "owtt_mode.h"
#include "owtt_tx.h"
#include "owtt_rx.h"
#if OWTT_BENCH_LOAD
#include "owtt_load.h"
#endif


// $Z commands the timing and receiver code own. gnss and tx answer their
// own; the rest falls through to the modem.
static bool handle_experiment_command(const char *line)
{
  if (line == NULL) {
    return false;
  }

#if OWTT_BENCH_LOAD
  if (bench_load_command(line)) {
    return true;
  }
#endif

  if (handle_tx_command(line)) {
    return true;
  }

  if (strcmp(line, "$ZIGNOREPPSAFTER?") == 0) {
    char msg[64];
    snprintf(
      msg,
      sizeof(msg),
      "#IGNOREPPSAFTER,%lu",
      (unsigned long)ignore_pps_after_s
    );
    host_send_line(msg);
    return true;
  }

  static const char ignore_prefix[] = "$ZIGNOREPPSAFTER=";
  if (starts_with(line, ignore_prefix)) {
    const char *value_text = line + strlen(ignore_prefix);
    char *end = NULL;
    const unsigned long requested = strtoul(value_text, &end, 10);
    if (value_text[0] == '\0' || end == NULL || *end != '\0') {
      host_send_line("#IGNOREPPSAFTER,ERROR");
      return true;
    }

    if (requested == 0) {
      ignore_pps_after_s = 0;
      ignore_pps_deadline_ms = 0;
      ignore_pps_armed = false;
    } else {
      ignore_pps_after_s = (uint32_t)requested;
      ignore_pps_deadline_ms =
        millis() + (uint32_t)requested * 1000UL;
      ignore_pps_armed = true;
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "#IGNOREPPSAFTER,%lu", requested);
    host_send_line(msg);

    // Pair the experiment's state change with the rate that will be carried
    // into holdover, so the bag records both together.
    ocxo_cal_refresh_now();
    return true;
  }

  if (strcmp(line, "$ZOCXOCAL?") == 0) {
    ocxo_cal_report();
    return true;
  }

  if (strcmp(line, "$ZOCXOCAL=AUTO") == 0) {
    ocxo_cal_auto = true;
    pps_cal_reset();
    ocxo_apply_rate((uint64_t)EPOCH_TICKS_NOM << 32, OCXO_CAL_NOMINAL);
    ocxo_cal_report();
    return true;
  }

  static const char cal_prefix[] = "$ZOCXOCAL=";
  if (starts_with(line, cal_prefix)) {
    const char *value_text = line + strlen(cal_prefix);
    char *end = NULL;
    const long requested = strtol(value_text, &end, 10);
    if (value_text[0] == '\0' || end == NULL || *end != '\0' ||
        requested > OCXO_RATE_MAX_PPB || requested < -OCXO_RATE_MAX_PPB) {
      host_send_line("#OCXOCAL,ERROR");
      return true;
    }

    // Pinning the rate also stops auto-estimation, so =0 reproduces the
    // original fixed-nominal behaviour exactly for A/B holdover runs.
    ocxo_cal_auto = false;
    pps_cal_reset();
    ocxo_apply_rate(ocxo_step_from_ppb((int32_t)requested), OCXO_CAL_MANUAL);
    ocxo_cal_report();
    return true;
  }

  if (strcmp(line, "$ZTEMP?") == 0) {
    if (!die_c_valid) {
      sample_die_temp();
    }
    if (die_c_valid) {
      emit_tempmon_line();
    } else {
      host_send_line("#TEMPMON,NA");
    }
    return true;
  }

  if (strcmp(line, "$ZOWTTHEADER?") == 0) {
    emit_owtt_csv_header();
    return true;
  }

  if (strcmp(line, "$ZZEROSTART?") == 0) {
    char msg[64];
    if (!bench_epoch_active) {
      host_send_line("#ZEROSTART,OFF");
    } else {
      snprintf(
        msg,
        sizeof(msg),
        "#ZEROSTART,H,%lld",
        (long long)current_epoch_utc_second
      );
      host_send_line(msg);
    }
    return true;
  }

  if (strcmp(line, "$ZZEROSTART=OFF") == 0) {
    bench_epoch_stop();
    host_send_line("#ZEROSTART,OFF");
    return true;
  }

  if (strcmp(line, "$ZZEROSTART") == 0 || starts_with(line, "$ZZEROSTART=")) {
    int64_t unix_second = 0;
    if (line[11] == '=') {
      const char *value_text = line + 12;
      char *end = NULL;
      unix_second = (int64_t)strtoll(value_text, &end, 10);
      if (value_text[0] == '\0' || end == NULL || *end != '\0' || unix_second < 0) {
        host_send_line("#ZEROSTART,ERROR");
        return true;
      }
    }
    bench_epoch_start(unix_second);
    char msg[64];
    snprintf(
      msg,
      sizeof(msg),
      "#ZEROSTART,H,%lld",
      (long long)unix_second
    );
    host_send_line(msg);
    return true;
  }

  return false;
}


static void handle_host_line(char *line)
{
  trim_spaces(line);

  #if ENABLE_USB_DEBUG
    Serial.print("HOST_RX: ");
    Serial.println(line);
  #endif

    if (line[0] == '\0') {
      return;
    }

    if (handle_gnss_debug_command(line)) {
      return;
    }

    if (handle_gnss_utc_query(line)) {
      return;
    }

    if (handle_experiment_command(line)) {
      return;
    }

    if (config_pending()) {
      if (starts_with(line, "$Y")) {
        host_send_config_error(line, "BUSY");
      } else {
        host_send_line("#E,Y,BUSY");
      }
      return;
    }

    if (handle_config_command(line)) {
      return;
    }

    if (update_latest_gps_from_host(line)) {
      return;
    }

    if (update_latest_telemetry_from_host(line)) {
      return;
    }

    modem_send_command_no_terminator(line);
}


void handle_host_frame(const uint8_t *frame, size_t n)
{
  if (frame == NULL || n == 0) {
    return;
  }

  size_t payload_start = 0;
  size_t nbytes = 0;
  if (fa_host_tx_header(frame, n, &payload_start, &nbytes) == 1 &&
      payload_start + nbytes == n) {
    if (config_pending()) {
      host_send_line("#E,Y,BUSY");
      return;
    }
    // $K is host-only (store telemetry). Do not write "$K..." to the modem.
    if (n >= 2 && frame[0] == '$' && frame[1] == 'K') {
      update_latest_telemetry_from_bytes(frame + payload_start, nbytes);
      return;
    }
    modem_send_bytes(frame, n);
    return;
  }

  // A text command cannot hold a NUL: the line would be cut short at it.
  char line[LINE_MAX];
  if (!frame_as_cstring(frame, n, line, sizeof(line))) {
    host_send_line("#E,FRAME,NUL,HOST");
    return;
  }
  handle_host_line(line);
}
