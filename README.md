# succor-sketches

Teensy 4.1 firmware for one-way travel time (OWTT) ranging with Succorfish
NM3 modems.

| Folder | What it is |
|---|---|
| [`owtt_teensy/`](owtt_teensy/README.md) | The firmware on the sticks. LoLo moves to it at its next reflash; until then the LoLo tube runs `OWTT_Modem_LOLO_ver3`. It sits between the host computer and the modem, timestamps PPS and the modem's receive flag on a 10 MHz OCXO, and bridges the GNSS receiver. |
| [`tools/squarewave/`](tools/squarewave/README.md) | Bench square-wave generators for timing tests. |

The host side is [`serial_ping_pkg`](https://github.com/NinjaTuna007/serial_ping_pkg),
which pins this repo as a submodule.

## Build

Arduino CLI with the Teensy platform. The firmware needs the Dual Serial USB
type: the second USB port is the GNSS bridge.

```bash
arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial2 owtt_teensy
```

Older sketches (the LoLo modem versions, `owtt_stick_v1`, the micro-ROS
experiments) are in git history. `c0f0348` is the last commit that has them,
e.g. `git show c0f0348:OWTT_Modem_LOLO_ver3/OWTT_Modem_LOLO_ver3.ino`.
