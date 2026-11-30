# owtt_teensy

The OWTT front-end firmware for the sticks (and for the LoLo tube from its next reflash; it runs `OWTT_Modem_LOLO_ver3` until then): host protocol, OCXO timing, GNSS bridge, and the e-ink panel. Each part is its own file so you can open the one you are working on.

Start here, then `owtt_teensy.ino`. The command and timing writeup is [Protocol and timing](#protocol-and-timing) at the end of this page.

## How to read it

1. This page, for the map.
2. `owtt_teensy.ino`. That is the whole loop. If you understand the order of calls there, you understand what the board does each time around.
3. [Protocol and timing](#protocol-and-timing) when you need `$Y`, `$G`, `$K`, `$Z`, the on-air timestamp, or `#I`.
4. One other file only when the loop calls into it. The `.h` next to a `.cpp` is the short list of functions other files are allowed to call. Everything else in that `.cpp` is private to it.

`owtt_config.h` is pins, baud rates, and limits. `owtt_state.h` is the variables that more than one file has to share. A variable used by only one file stays in that file.

## What one pass of `loop()` does

The order matters. Timing is latched before serial work so a slow host write cannot move the capture stamp. The stamp itself is taken in the GPT2 interrupt; the loop only reads it.

The GPT2 input-capture unit latches the counter on the PPS edge (pin 40) and the modem receive flag (pin 15). The board prints `#CAPTURE,GPT2` at boot.

1. `service_gnss_bridge` copies the X20P UART to the second USB port and feeds the UBX parser. The parser does not remove or change any byte.
2. `process_timing_events` applies a PPS edge, a holdover tick, or a modem receive-flag capture.
3. Host bytes are assembled and handled immediately. `$Y` configures the board. `$G` and `$K` store a payload. `$Z` is a query. Anything else is forwarded to the modem.
4. Modem bytes are forwarded to the host first. In receiver mode the board then adds `#I` and `#OWTT`.
5. `execute_auto_tx_if_due` sends the scheduled `$B` if this epoch is a transmit epoch. Host commands in this same pass already ran, so they win over the schedule.
6. The e-ink status is updated, if the breakout was found at boot. `owtt_epd_begin()` writes and reads the panel board's SPI SRAM. The host port says `#EPD,PRESENT` or `#EPD,ABSENT`. Absent means no painter thread, no 13-second refresh, and no further SPI to the panel. Pin 13 is that panel's SPI clock. Do not use it as the onboard LED.
7. Die temperature is logged on the host port as `#TEMPMON`. That is the MCU, not the OCXO crystal.

## Files

| File | What it owns |
|---|---|
| `owtt_teensy.ino` | `setup` and `loop` |
| `owtt_host.cpp` | Sends each host record to the command that owns it, else to the modem; the timing `$Z` commands |
| `owtt_mode.cpp` | `$Y`: mode, modem address, the change pending until `#A`, and the e-ink status |
| `owtt_tx.cpp` | Stored `$G` / `$K`, the timestamp envelope, the scheduled `$B`, `$ZPAYLOADTTL`, `$ZTXWARN` |
| `owtt_rx.cpp` | The modem port: forwards each frame to the host, hands `#A` / `E` to a pending `$Y` and a heard `#B` to the round-robin, and in receiver mode adds `#I` and `#OWTT` |
| `owtt_clock.cpp` | 10 MHz counter, PPS, holdover, OCXO calibration, `#TEMPMON` |
| `owtt_gnss.cpp` | X20P bridge and binding UTC to a PPS edge |
| `owtt_io.cpp` | Writes to the host port and the modem UART |
| `owtt_epd.cpp` | Tricolor status panel |
| `owtt_frame.cpp` | Cutting one `$B` / `$K` / `#B` record out of a byte stream |
| `owtt_ubx.cpp` | UBX framing and checksum. UTC binding stays in `owtt_gnss.cpp` |

## Ports

Tools → USB Type → Dual Serial.

| Port | Role |
|---|---|
| `Serial` | Host. `$Y` `$G` `$K` `$Z`, and modem traffic |
| `SerialUSB1` | Transparent GNSS bridge. Do not send host commands here |
| `Serial1` | Modem, 9600 |
| `Serial2` | ZED-X20P UART |

The board boots in wire mode: host bytes go to the modem, modem bytes go to the host, until a `$Y` says otherwise. `$Y`, `$G` and `$K` are the board's own commands in every mode and never reach the modem.

## Bench build

`owtt_config.h` has two switches for bench tests. Both are 0 in the build that goes on the sticks and LoLo.

- `OWTT_BENCH_LOAD 1` compiles in the load generator (`owtt_load.cpp`). It adds the commands below. Every one of them is off until asked.
  - `$ZLOAD=<LOOP|ISR|NEST>,<min_ms>,<max_ms>,<busy_us>[-<busy_max_us>][,<prio>]` runs periodic busy work. `$ZLOAD=OFF` stops it. `$ZLOAD?` reports it as `#LOAD,...`.
  - `$ZGPIOPRIO=<n>` / `$ZGPIOPRIO?` set or report the GPIO interrupt priority (`#GPIOPRIO,<n>`). It matters only with `OWTT_BENCH_GPIO_CAPTURE 1` and `$ZLOAD=NEST`; otherwise it changes nothing.
  - `$ZTICKHZ=<hz>` / `$ZTICKHZ?` floor the PPS and receive-flag stamps to a coarser tick (`#TICKHZ,<hz>`).
- `OWTT_BENCH_GPIO_CAPTURE 1` needs `OWTT_BENCH_LOAD 1`. It reads the counter from GPIO edge interrupts on the same pins instead of GPT2 capture, which adds interrupt latency to both stamps. It also reports every PPS interval as `#PPSDT,<ticks>`. The board then prints `#CAPTURE,GPIO,PPSDT` at boot. One pad cannot feed both GPT2 capture and a GPIO interrupt, so a board runs one or the other.

## Reading old bags

The third column of `#OWTT` (`tx_us`) is the transmit time in absolute unix microseconds, like `rx_us` next to it. Firmware built before 2026-11-30 put the transmit time-of-minute there (`ss * 1e6 + fraction`), so in older bags that column is not comparable with `rx_us`. `tof_us` was absolute in both, and is what ranging uses.

Older firmware also printed a bare `#INA` where this one prints `#E,I,NO_CAPTURE`, `#E,I,NO_UTC` or `#E,I,BAD_TX_STAMP`, and `#E,I,NOT_R` on every frame a transmitter heard.

## Build and flash

```bash
arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial2 owtt_teensy
arduino-cli upload  --fqbn teensy:avr:teensy41:usb=serial2 --port <usb port> owtt_teensy
```

## Protocol and timing

Teensy 4.1 bridge between the host (LoLo or a stick computer) and the Succorfish modem.

Two payloads ride on the scheduled broadcast: GPS ($G) and telemetry ($K).
```text
- Host command "$K<nn><payload>" stores opaque telemetry (length-prefixed
  so the payload may contain CR/LF/NUL). ASCII "$K<payload>\r\n" still
  works when the two bytes after "$K" are not digits.
- The Teensy shunts those bytes on air (timestamp envelope + payload).
  It does not prefix TEL: — DCCL id (or ASCII lat,lon) is the type.
- #I is emitted for any timestamped broadcast once UTC is bound, GPS or
  opaque. Decoding the application payload is the host's job.
```

The GNSS bridge is byte-transparent in both directions. Bytes received from
the X20P are also observed by a passive UBX parser so UBX-NAV-TIMEUTC can be
used internally without removing or changing any byte sent to the PC.

### Main behavior

```text
- By default the Teensy boots in WIRE mode.
- Host commands normally pass directly to the modem.
- Modem responses/messages are always forwarded to the host first.
- Special Teensy config commands start with $Y and are not forwarded.
- $G and $K are board commands in every mode and never reach the modem.
  Outside transmitter mode they are refused with #E,G,NOT_T / #E,K,NOT_T.
- A record that grows past 256 bytes without an end is dropped and
  reported as #E,FRAME,OVERFLOW,<HOST|MODEM>. A host text line holding a
  NUL is dropped and reported as #E,FRAME,NUL,HOST.
```

### Runtime config command

```text
$Y<own_id><mode><args>
```

### Examples

```text
$Y007W
   Set modem address to 007, then enter WIRE mode.
   Host <-> Teensy <-> Modem, no extra behavior.

$Y101R
   Set modem address to 101, then enter RECEIVER mode.
   Modem messages are forwarded to host first.
   After a timestamped #B/#U, Teensy sends:
       #I<tof_us>
   after the raw modem message.

$Y042T0001s
   Set modem address to 042, then enter TRANSMITTER mode.
   listen_id = 000 means first leader.
   Broadcast latest stored GPS every second (period 1). With a longer
   period the slots are the UTC seconds that are a multiple of it (see
   "Automatic transmitter broadcast").

$Y042T0074s
   Set modem address to 042, then enter TRANSMITTER mode.
   Wait until a modem message/frame from source 007 is received.
   Then broadcast latest stored GPS after 4 PPS/holdover epochs.
```

### Robust config behavior

```text
- On valid $Y config, Teensy sends $A<own_id> to the modem.
- New config is applied only after modem confirms with #A<own_id>.
- If modem replies E or times out, old config remains active.
- While config is pending, host commands are rejected with BUSY.
```

### GPS update command, transmitter mode only

```text
$G<lat>,<lon>
   Updates internal latest GPS variable only.
   Not forwarded directly to modem.
   Refused with #E,G,NOT_T (not a transmitter), #E,G,BAD_COORDS (not
   <lat>,<lon>) or #E,G,BAD_LEN (over 64 bytes).
```

### Telemetry update command, transmitter mode only

```text
$K<nn><payload>
   Updates internal latest telemetry variable only. nn is the two-digit
   byte length of <payload> (same rule as $B). The payload may contain
   any byte (DCCL, CRC-8, CR/LF). Not forwarded to the modem.
   "$K" is used (not "$T") because "$T" is an existing Succorfish modem
   command. Bytes are stored and broadcast as-is (no TEL: prefix).
   ASCII "$K<payload>\r\n" is still accepted when the two bytes after
   "$K" are not digits.
   When telemetry is valid it takes precedence over GPS for the
   scheduled broadcast (see below).
   Refused with #E,K,NOT_T (not a transmitter), #E,K,TOO_SHORT (under 2
   bytes, which the broadcast never sends) or #E,K,TOO_LONG (over 64).
```

### Automatic transmitter broadcast

```text
$Bnn<envelope><lat>,<lon>     (GPS frame, when no telemetry is set)
$Bnn<envelope><payload>       (telemetry / DCCL, when telemetry is set)
   Sent to modem on scheduled PPS/holdover epoch.
   nn is the byte length of the broadcast payload (the bytes after nn).
```

The first leader (`listen_id` 000) broadcasts on the epochs whose UTC second
is a multiple of the period: `utc_unix_s % period == 0`. Every host can then
tell from its own clock when the leader keys the modem, and keep its own
commands out of the half second after each broadcast, when the leader's modem
is deaf. The board does not broadcast until UTC is bound to the PPS
(`#TXWARN,NO_UTC` with `$ZTXWARN=1`). UTC stays bound through holdover. A
slot missed because the loop stalled past it is dropped, not sent late, and
each UTC second is keyed at most once. A round-robin follower broadcasts
`period` epochs after the epoch in which it heard its predecessor's `#B`, so
its phase depends on when that `#B` was decoded.

### Receiver telemetry handling

Any timestamped `#B`/`#U` (GPS ASCII or opaque `$K` bytes) is forwarded to the
host, then `#I<tof_us>` is emitted when UTC is bound. Decoding DCCL / ASCII
is the host's responsibility. `#I` does not require a `TEL:` marker.

### Receiver timing

```text
- External 10 MHz OCXO clock into pin 14.
- PPS into pin 40 for synchronization of vehicles.
- RxS flag into pin 15 for acoustic packet/header detection.
- GPT2 counts the raw 10 MHz OCXO (1 tick = 0.1 us). The true tick rate is
  measured against PPS (see OCXO rate calibration below) because the oscillator's
  calibration tolerance alone is enough to dominate holdover error.
- If PPS disappears, GPT2 compare keeps virtual 1-second epochs
  using the OCXO holdover clock, advanced at the measured rate.
```

### Receiver output order (after a timed modem line, when UTC is valid)

```text
1. Forward the raw modem frame to the host as bytes + CRLF, e.g.
   #Bxxxnndd...
   #B00722<lat>,<lon>
   (payload may contain CR/LF; the host ROS driver length-prefixes #B/#U)
2. Optional UTC-labelled capture residual (EMIT_RX_UTC_LINE):
     #J<rx_utc_unix_s>,<delta_us>
3. Absolute one-way travel time (TX stamp -> RX capture), for ROS ranging:
     #I<tof_us>
4. Full CSV context row for bags / post-analysis:
     #OWTT,<seq>,<src>,<tx_us>,<rx_us>,<tof_us>,<delta_us>,...
   tx_us and rx_us are both absolute unix microseconds.
Independently, one #TEMPMON line every few seconds from loop() (see below).
Instead of #I/#OWTT, a receiver says why it has no time:
     #E,I,NO_CAPTURE      no receive-flag stamp waiting for this frame
     #E,I,NO_UTC          the receive epoch has no UTC label yet
     #E,I,BAD_TX_STAMP    guard only: the envelope parser already turns a
                          bad ss into PARSE, and the fraction is always 0
     #E,I,TOF_IMPLAUSIBLE,<tof_us>
     #E,I,PARSE           no timestamp envelope in the frame
A transmitter or wire-mode board prints none of these.
```

### GNSS diagnostics from the first USB/host port

```text
$ZGNSS?
   One-shot activity report plus the newest observed NMEA sentence.
$ZGNSSDEBUG=1
   Enable one human-readable GNSS summary per second.
$ZGNSSDEBUG=0
   Disable live summaries.
$ZGNSSBAUD=<baud>
   Change only the Teensy Serial2 listening baud, e.g. 38400 or 115200.
```

### GNSS UTC status query from the host

```text
$ZUTC?
   Returns the maintained epoch UTC and reports PPS_LOCKED/HOLDOVER.
```

### Experiment controls

```text
$ZPAYLOADTTL=1    Expire latest $G/$K after 1 PPS/holdover epoch (default).
$ZPAYLOADTTL=0    Keep the latest payload indefinitely (bench/debug only).
$ZPAYLOADTTL=N    Expire it after N PPS/holdover epochs.
$ZTXWARN=1/0      Enable/disable one-shot TX warnings (default off).
$ZOWTTHEADER?     Reprint the #OWTT CSV column header.
$ZTEMP?           Latest on-die TEMPMON reading as #TEMPMON.
$ZZEROSTART       Bench only. This instant is epoch zero on the OCXO
                  counter, unix second 0, holdover ('H'). Pin-40 edges
                  are ignored until $ZZEROSTART=OFF, so two boards can
                  share the timebase even if one of them has PPS.
                  $ZZEROSTART=<unix_s> uses that second.
                  $ZZEROSTART? reports.
```

$Z commands are handled even while a $Y modem config is pending, so the host may send them right after the $Y receiver/transmitter config.

### OCXO holdover experiment

```text
$ZIGNOREPPSAFTER=0    Never ignore PPS (default; all normal sticks).
                      Clears any armed deadline; next real PPS re-locks.
$ZIGNOREPPSAFTER=N    After N seconds from *this command* (not Teensy boot),
                      stop accepting real PPS captures. last_real_pps_tick
                      then goes stale and timing drifts into OCXO holdover
                      (PPS_TIMEOUT_TICKS later), as if the PPS wire were cut.
                      Payloads are stamped 'H' and $ZUTC? reports HOLDOVER.
                      Re-send =0 then =N to restart the countdown (e.g. ROS
                      driver restart mid-run).
$ZIGNOREPPSAFTER?     Report the configured delay (seconds, 0 = disabled).

Either form of $ZIGNOREPPSAFTER= also refreshes the OCXO rate from every
PPS edge collected so far and echoes #OCXOCAL, so the rate carried into
holdover is the freshest available and is logged next to the arming line.
A rate pinned with $ZOCXOCAL=<ppb> is left untouched.
```

### OCXO rate calibration

```text
$ZOCXOCAL?        Report the current rate as
                    #OCXOCAL,<N|M|F|S>,<ppb>,<ticks_per_s>,<samples>,<span_s>,<pairs>
                  N = nominal (no measurement yet), M = measured from PPS,
                  F = pinned by command, S = last measured ppb restored
                  from EEPROM (ring still empty). ppb is the offset from
                  nominal. A stored offset is kept until a new ring is
                  tighter than that store plus datasheet aging (see
                  OCXO_AGING_* in owtt_config.h). A shorter ring does not replace a
                  longer one while the store is still the better bound.
$ZOCXOCAL=AUTO    Resume estimating from PPS (default). Clears the ring and
                  falls back to nominal until enough edges accumulate.
                  Does not erase the stored ppb; the next boot still
                  starts from S.
$ZOCXOCAL=<ppb>   Pin the rate to a known offset and stop estimating, e.g.
                  from a previous dive. $ZOCXOCAL=0 pins nominal 1e7 ticks
                  per second, reproducing the pre-calibration behaviour for
                  A/B holdover comparisons.
```

Calibration needs roughly a minute of PPS lock before it improves on
nominal, and keeps improving until the ring fills (~8.5 min). #OCXOCAL is
emitted on the first measurement, whenever the rate moves by >=5 ppb, and
once more at the moment holdover is entered, so the applied rate is
recoverable from the bag.

Resolution scales with ring depth, since pairs straddle half the ring:
512 samples give a 256 s baseline and a 0.39 ppb grid, but the 64-sample
minimum gives only 32 s and 3.1 ppb. Any PPS outage clears the ring, so
check `<samples>` in `#OCXOCAL` before trusting a rate. Every `#OWTT` row also
carries the receiver's rate and state in `rx_ocxo_ppb` / `rx_ocxo_cal`, and
the on-die TEMPMON reading in `rx_die_c`.

### On-die temperature (i.MX RT1062 TEMPMON)

The Teensy 4.1 silicon has a factory-calibrated junction sensor, already
started by the core. It is the MCU die, not the OCXO crystal: useful for
tagging a holdover residual with enclosure / diurnal temperature, not for
subtracting a tempco. Polled from loop() every few seconds, never from
the PPS/epoch path: tempmonGetTemp() busy-waits on VALID (usually already
set; ~90 us worst case), and a USB emit can stall much longer than that.
A TeensyThreads worker is the wrong tool here — the e-ink thread exists
because display() blocks for ~13 s. Emitted as

```text
#TEMPMON,<epoch>,<P|H>,<die_c>
```

so a 36-hour bag still has a temperature axis through acoustic dropouts.
`$ZTEMP?` reprints the latest reading.

### Timestamped acoustic payload

```text
T<ss>|<seq:hex>|<P/H/W>[|<holdover:hex>]|<GPS-or-TEL-payload>
```

ss = transmit UTC time-of-minute (seconds, 0-59). Broadcasts are epoch/PPS
-aligned so the sub-second fraction is always ~0 and is omitted. Full unix
seconds are redundant (propagation is only a few seconds); the receiver
resolves the minute against its own UTC. holdover is emitted only when
non-zero (transmitter free-running); locked transmitters omit the field.

### Notes

```text
- #I<tof_us> is the one-way travel time from the envelope TX stamp to
  the local RX capture (absolute, can exceed 1e6 us).
- Ranging (sound velocity, offsets, calibration) is a ROS/host concern.
- For reactive round-robin, follower delay must be large enough for:
    propagation_time + acoustic_packet_duration + guard
  otherwise the follower may learn too late that its trigger leader spoke.
```
