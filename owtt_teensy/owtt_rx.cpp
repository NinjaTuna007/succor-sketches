// Receiver side: the timestamp envelope on a heard #B/#U, and the #I / #OWTT
// lines built from it and the receive-flag capture.


#include "owtt_state.h"
#include "owtt_io.h"
#include "owtt_clock.h"
#include "owtt_rx.h"
#include "owtt_mode.h"
#include "owtt_tx.h"


static bool parse_timestamp_envelope( const char *raw_payload, size_t raw_n, TimedPayloadInfo *out);
static bool extract_timed_payload_from_modem_frame( const uint8_t *frame, size_t frame_len, TimedPayloadInfo *out);
static bool split_gps_payload( const char *payload, char *lat, size_t lat_size, char *lon, size_t lon_size);
static bool resolve_tx_time_us( uint8_t tx_ss, uint32_t tx_fraction_us, int64_t rx_time_us, int64_t *out_tx_time_us);
static void maybe_emit_receiver_delta_after_modem_frame( const uint8_t *frame, size_t frame_len);


static bool parse_timestamp_envelope(
  const char *raw_payload,
  size_t raw_n,
  TimedPayloadInfo *out)
{
  if (raw_payload == NULL || out == NULL || raw_n < 8 || raw_payload[0] != 'T') {
    return false;
  }

  // T<ss>|<seq:hex>|<mode>[|<holdover:hex>]|<application>
  // Application may be GPS ASCII or opaque bytes (DCCL). Do not require GPS.
  char *end = NULL;
  const unsigned long ss = strtoul(raw_payload + 1, &end, 10);
  if (end == raw_payload + 1 || end == NULL || *end != '|' || ss > 59UL) {
    return false;
  }
  if ((size_t)(end - raw_payload) >= raw_n) {
    return false;
  }

  const char *seq_start = end + 1;
  const unsigned long seq = strtoul(seq_start, &end, 16);
  if (end == seq_start || end == NULL || *end != '|' || seq > 0xFFFFUL) {
    return false;
  }
  if ((size_t)(end - raw_payload) >= raw_n) {
    return false;
  }

  const char *mode_start = end + 1;
  if ((size_t)(mode_start - raw_payload) + 2 > raw_n ||
      (mode_start[0] != 'P' && mode_start[0] != 'H' && mode_start[0] != 'W') ||
      mode_start[1] != '|') {
    return false;
  }

  const char *application = mode_start + 2;
  unsigned long tx_holdover_age = 0;
  if (mode_start[0] == 'H') {
    const char *age_start = application;
    const unsigned long age = strtoul(age_start, &end, 16);
    if (end == age_start || end == NULL || *end != '|') {
      return false;
    }
    if ((size_t)(end - raw_payload) >= raw_n) {
      return false;
    }
    tx_holdover_age = age;
    application = end + 1;
  }

  const size_t app_off = (size_t)(application - raw_payload);
  if (app_off >= raw_n) {
    return false;
  }
  const size_t app_n = raw_n - app_off;
  if (app_n < 1 || app_n >= sizeof(out->application_payload)) {
    return false;
  }

  out->timestamped = true;
  out->tx_ss = (uint8_t)ss;
  out->tx_fraction_us = 0;
  out->sequence = (uint16_t)seq;
  out->tx_timing_mode = mode_start[0];
  out->tx_holdover_age_s = (uint32_t)tx_holdover_age;
  memcpy(out->application_payload, application, app_n);
  out->application_payload[app_n] = '\0';
  return true;
}


static bool extract_timed_payload_from_modem_frame(
  const uint8_t *frame,
  size_t frame_len,
  TimedPayloadInfo *out)
{
  if (frame == NULL || out == NULL || frame_len < 4) {
    return false;
  }

  memset(out, 0, sizeof(*out));
  strcpy(out->source_id, "000");
  char raw_payload[MODEM_PAYLOAD_MAX + 1] = {0};
  size_t n = 0;
  size_t payload_off = 0;

  if (frame[0] == '#' && frame[1] == 'B') {
    if (frame_len < 7 ||
        !valid_3_digit_id((const char *)frame + 2) ||
        !parse_two_digit_len((const char *)frame + 5, &n)) {
      return false;
    }
    out->source_id[0] = (char)frame[2];
    out->source_id[1] = (char)frame[3];
    out->source_id[2] = (char)frame[4];
    out->source_id[3] = '\0';
    payload_off = 7;
  } else if (frame[0] == '#' && frame[1] == 'U') {
    if (!parse_two_digit_len((const char *)frame + 2, &n)) {
      return false;
    }
    payload_off = 4;
  } else {
    return false;
  }

  if (n > MODEM_PAYLOAD_MAX || frame_len < payload_off + n) {
    return false;
  }

  memcpy(raw_payload, frame + payload_off, n);
  raw_payload[n] = '\0';

  return parse_timestamp_envelope(raw_payload, n, out);
}


void emit_owtt_csv_header()
{
  host_send_line(
    "#OWTT_HEADER,seq,src,tx_us,rx_us,tof_us,delta_us,"
    "rx_mode,rx_holdover_age_s,rx_gnss_age_ms,tx_mode,"
    "tx_holdover_age_s,decode_delay_ms,lat,lon,"
    "rx_ocxo_ppb,rx_ocxo_cal,rx_die_c"
  );
}


static bool split_gps_payload(
  const char *payload,
  char *lat, size_t lat_size,
  char *lon, size_t lon_size)
{
  if (payload == NULL || lat == NULL || lon == NULL ||
      lat_size == 0 || lon_size == 0 || !looks_like_gps_coords(payload)) {
    return false;
  }

  const char *comma = strchr(payload, ',');
  if (comma == NULL) {
    return false;
  }

  const size_t lat_len = (size_t)(comma - payload);
  const size_t lon_len = strlen(comma + 1);
  if (lat_len >= lat_size || lon_len >= lon_size) {
    return false;
  }

  memcpy(lat, payload, lat_len);
  lat[lat_len] = '\0';
  memcpy(lon, comma + 1, lon_len + 1);
  return true;
}


// Resolve a compact envelope stamp (ss, fraction_us) against the local UTC
// minute. One-way travel time is at most a few seconds, so the TX minute is
// whichever candidate lands closest to the RX capture time (window ±30 s).
static bool resolve_tx_time_us(
  uint8_t tx_ss,
  uint32_t tx_fraction_us,
  int64_t rx_time_us,
  int64_t *out_tx_time_us)
{
  if (out_tx_time_us == NULL || tx_ss > 59U || tx_fraction_us > 999999UL) {
    return false;
  }

  const int64_t rx_second = rx_time_us / 1000000LL;
  const int64_t minute_start = (rx_second - (rx_second % 60LL)) / 60LL * 60LL;

  int64_t best_tx = 0;
  int64_t best_abs = 0;
  bool have_best = false;

  for (int m = -1; m <= 1; ++m) {
    const int64_t cand =
      (minute_start + (int64_t)m * 60LL + (int64_t)tx_ss) * 1000000LL +
      (int64_t)tx_fraction_us;
    const int64_t diff = cand > rx_time_us
      ? cand - rx_time_us
      : rx_time_us - cand;
    if (!have_best || diff < best_abs) {
      best_abs = diff;
      best_tx = cand;
      have_best = true;
    }
  }

  *out_tx_time_us = best_tx;
  return true;
}


static void maybe_emit_receiver_delta_after_modem_frame(
  const uint8_t *frame, size_t frame_len)
{
  // Only attempt OWTT on broadcast/unicast data frames.
  if (frame == NULL || frame_len < 2 ||
      frame[0] != '#' || (frame[1] != 'B' && frame[1] != 'U')) {
    return;
  }

  // A transmitter hears its predecessor's #B every round: nothing to time.
  if (cfg.mode != MODE_RECEIVER) {
    return;
  }

  TimedPayloadInfo payload_info = {};
  if (!extract_timed_payload_from_modem_frame(frame, frame_len, &payload_info)) {
    host_send_line("#E,I,PARSE");
    return;
  }

  int32_t delta_us = 0;
  bool rx_utc_valid = false;
  int64_t rx_utc_second = 0;
  uint32_t rx_holdover_age_s = 0;
  uint32_t rx_gnss_age_ms = 0;
  char rx_timing_mode = 'W';
  uint32_t decode_delay_ms = 0;
  char info[32];

  if (!consume_delta(
        &delta_us,
        &rx_utc_valid,
        &rx_utc_second,
        &rx_holdover_age_s,
        &rx_gnss_age_ms,
        &rx_timing_mode,
        &decode_delay_ms)) {
    // No receive-flag stamp waiting for this frame: the flag fired before
    // this board switched to receiver, PPS was not valid yet, or the stamp
    // went to an earlier frame.
    host_send_line("#E,I,NO_CAPTURE");
    return;
  }

  // Optional debug: which local epoch second + local delta the capture used.
  if (EMIT_RX_UTC_LINE && rx_utc_valid) {
    char utc_info[64];
    snprintf(
      utc_info,
      sizeof(utc_info),
      "#J%lld,%ld",
      (long long)rx_utc_second,
      (long)delta_us
    );
    host_send_line(utc_info);
  }

  // The receive epoch has no UTC label yet, so there is no absolute time.
  if (!rx_utc_valid) {
    host_send_line("#E,I,NO_UTC");
    return;
  }

  const int64_t rx_time_us =
    rx_utc_second * (int64_t)EPOCH_US + (int64_t)delta_us;

  int64_t tx_time_us = 0;
  if (!resolve_tx_time_us(
        payload_info.tx_ss,
        payload_info.tx_fraction_us,
        rx_time_us,
        &tx_time_us)) {
    // Guard only: parse_timestamp_envelope already refuses ss > 59 (that frame
    // is #E,I,PARSE) and the envelope carries no fraction, so this cannot
    // fire with today's transmitters.
    host_send_line("#E,I,BAD_TX_STAMP");
    return;
  }

  const int64_t tof_us = rx_time_us - tx_time_us;

  // Reject physically impossible travel times instead of emitting them. A
  // negative TOF or one beyond OWTT_MAX_PLAUSIBLE_TOF_US means the RxS
  // capture was paired with the wrong #B decode (mispairs are quantized in
  // whole TX periods) or a timing transient slipped through — surface it as
  // a diagnostic, never as ranging data.
  if (tof_us < 0 || tof_us > OWTT_MAX_PLAUSIBLE_TOF_US) {
    char err[48];
    snprintf(err, sizeof(err), "#E,I,TOF_IMPLAUSIBLE,%lld", (long long)tof_us);
    host_send_line(err);
    return;
  }

  // #I = absolute one-way travel time (TX stamp -> RX capture), in µs.
  // Unlike the old local-delta #I, this is not bounded by the 1 s epoch.
  snprintf(info, sizeof(info), "#I%lld", (long long)tof_us);
  host_send_line(info);

  char lat[24] = {0};
  char lon[24] = {0};
  split_gps_payload(
    payload_info.application_payload,
    lat, sizeof(lat),
    lon, sizeof(lon)
  );

  char die[16];
  format_die_c(die, sizeof(die));

  char row[352];
  snprintf(
    row,
    sizeof(row),
    "#OWTT,%u,%s,%lld,%lld,%lld,%ld,%c,%lu,%lu,%c,%lu,%lu,%s,%s,%ld,%c,%s",
    (unsigned int)payload_info.sequence,
    payload_info.source_id,
    (long long)tx_time_us,
    (long long)rx_time_us,
    (long long)tof_us,
    (long)delta_us,
    rx_timing_mode,
    (unsigned long)rx_holdover_age_s,
    (unsigned long)rx_gnss_age_ms,
    payload_info.tx_timing_mode,
    (unsigned long)payload_info.tx_holdover_age_s,
    (unsigned long)decode_delay_ms,
    lat,
    lon,
    (long)ocxo_rate_ppb,
    ocxo_cal_state_char(),
    die
  );
  host_send_line(row);
}


void handle_modem_frame(const uint8_t *frame, size_t n)
{
  if (frame == NULL || n == 0) {
    return;
  }

#if ENABLE_USB_DEBUG
  Serial.print("Received from Succor: ");
  Serial.write(frame, n);
  Serial.println();
#endif

  host_send_frame(frame, n);

  char line[LINE_MAX];
  if (frame_as_cstring(frame, n, line, sizeof(line)) &&
      handle_pending_config_modem_line(line)) {
    return;
  }

  if (cfg.mode == MODE_WIRE) {
    return;
  }

  maybe_emit_receiver_delta_after_modem_frame(frame, n);
  maybe_schedule_round_robin_tx_from_modem_frame(frame, n);
}
