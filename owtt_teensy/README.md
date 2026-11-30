# owtt_teensy

The OWTT front-end firmware for the sticks (and for the LoLo tube from its next reflash; it runs `OWTT_Modem_LOLO_ver3` until then): host protocol, OCXO timing, GNSS bridge, and the e-ink panel. Each part is its own file so you can open the one you are working on.

Start here, then `owtt_teensy.ino`. The command and timing writeup is the comment at the top of `owtt_radio.cpp`.

## How to read it

1. This page, for the map.
2. `owtt_teensy.ino`. That is the whole loop. If you understand the order of calls there, you understand what the board does each time around.
3. The top of `owtt_radio.cpp` when you need `$Y`, `$G`, `$K`, `$Z`, the on-air timestamp, or `#I`.
4. One other file only when the loop calls into it. The `.h` next to a `.cpp` is the short list of functions other files are allowed to call. Everything else in that `.cpp` is private to it.

`owtt_config.h` is pins, baud rates, and limits. `owtt_state.h` is the variables that more than one file has to share. A variable used by only one file stays in that file.

## What one pass of `loop()` does

The order matters. Timing is latched before serial work so a slow host write cannot move the capture stamp. The stamp itself is taken in the GPT2 interrupt; the loop only reads it.

The GPT2 input-capture unit latches the counter on the PPS edge (pin 40) and the modem receive flag (pin 15). Set `OWTT_GPIO_CAPTURE` to 1 in `owtt_config.h` to read the counter from GPIO edge interrupts on the same pins instead, which adds interrupt latency to both stamps. The board prints `#CAPTURE,GPT2` or `#CAPTURE,GPIO` at boot.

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
| `owtt_radio.cpp` | `$Y` `$G` `$K` `$Z`, scheduled `$B`, receiver `#I` |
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

## Reading old bags

The third column of `#OWTT` (`tx_us`) is the transmit time in absolute unix microseconds, like `rx_us` next to it. Firmware built before 2026-11-30 put the transmit time-of-minute there (`ss * 1e6 + fraction`), so in older bags that column is not comparable with `rx_us`. `tof_us` was absolute in both, and is what ranging uses.

Older firmware also printed a bare `#INA` where this one prints `#E,I,NO_CAPTURE`, `#E,I,NO_UTC` or `#E,I,BAD_TX_STAMP`, and `#E,I,NOT_R` on every frame a transmitter heard.

## Build and flash

```bash
arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial2 owtt_teensy
arduino-cli upload  --fqbn teensy:avr:teensy41:usb=serial2 --port <usb port> owtt_teensy
```
