# IR capture — AC remote reverse engineering

ESP-IDF firmware that captures the raw pulse timings of an AC remote with a 38 kHz
IR receiver and prints them over serial. First step toward decoding the protocol.

## Hardware

Use a **38 kHz demodulating IR receiver** (VS1838B, TSOP38238, TSOP4838 — 3 pins).
A reflective LM393 obstacle-sensor board will **not** work: it doesn't demodulate
the carrier and can't recover the remote's data.

| Receiver pin | ESP32   |
|--------------|---------|
| VCC          | 3V3     |
| GND          | GND     |
| OUT          | GPIO 4  |

OUT idles HIGH (~3.3 V) and pulses LOW under IR. No external pull-up needed.
To use a different pin, change `IR_RX_GPIO` in [main/ir_capture.c](main/ir_capture.c).
Avoid strapping pins (0/2/12/15 on the classic ESP32).

## Build, flash, monitor

Requires **ESP-IDF v5.1+** exported into your shell (`. $IDF_PATH/export.sh`).

```sh
idf.py set-target esp32          # or esp32s3 / esp32c3 — your actual chip
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor   # find the port: ls /dev/ttyUSB* /dev/ttyACM*
```

Exit the monitor with `Ctrl-]`.

## Reading the output

On boot you'll see `Listening for IR on GPIO 4...`. Point the remote at the
receiver and press a button. Each frame prints as:

```
=== frame: 99 symbols ===
+4500 -4400 +560 -560 +560 -1680 ...
raw[198] = {4500,4400,560,560,560,1680,...}
```

- `+t` = mark (carrier on), `-t` = space (carrier off), in **microseconds**.
- `raw[]` is a flat duration list, handy for pasting into analysis notes.

The same button should produce a consistent timing array; different buttons
differ. If nothing prints: check wiring and the GPIO number, and confirm OUT
sits at ~3.3 V when idle.

## Long AC frames

AC remotes send long frames. The hardware RMT block is small (64 symbols) and the
classic ESP32 has no RMT DMA, so the firmware **stitches** partial chunks together
until the frame ends — this works on any chip. If you're on an **ESP32-S3 / C6**,
you can instead capture a whole frame in one shot: enable `cfg.flags.with_dma` and
raise `IR_MEM_SYMBOLS` (see comments in [main/ir_capture.c](main/ir_capture.c)).
If a frame is truncated, increase `IR_FRAME_MAX`.

## Next steps (not in this project)

- Decode the timings into the AC protocol's bitstream / state.
- Add IR **transmit** (RMT TX with a 38 kHz carrier) to replay/control the AC.
