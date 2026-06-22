# Networked IR blaster — AC control (ESP-IDF)

ESP-IDF firmware that **learns** raw IR frames from an AC remote, stores them in
NVS, and **re-transmits** them through an IR LED — exposed over WiFi via a small
HTTP API and web page. Raw record-&-replay, so it works regardless of the AC's
protocol (handy since Blyss/Castorama units are unbranded OEM).

> For the higher-level "proper thermostat in Home Assistant" route via ESPHome,
> see [docs/ac-network-control-plan.md](docs/ac-network-control-plan.md). This
> project is the full DIY ESP-IDF alternative.

## Hardware

Use a **38 kHz demodulating IR receiver** (VS1838B / TSOP38238 — 3-pin). A
reflective LM393 obstacle sensor will **not** work (no carrier demodulation).

| Function | Part | ESP32 |
|----------|------|-------|
| Receive (learn) | VS1838B / TSOP38238 OUT | GPIO 14 |
| Transmit (send) | IR LED 940 nm via **NPN transistor** (2N2222) + ~100 Ω resistor | GPIO 4 |
| Power | VCC / GND | 3V3 / GND |

Drive the IR LED through a transistor (GPIO high → transistor on → LED on); a bare
GPIO can't source enough current for useful range. Change `IR_RX_GPIO` /
`IR_TX_GPIO` in [main/ir_blaster.c](main/ir_blaster.c) to match your wiring.

## Configure

Edit the top of [main/ir_blaster.c](main/ir_blaster.c):

```c
#define WIFI_SSID  "YOUR_WIFI_SSID"
#define WIFI_PASS  "YOUR_WIFI_PASSWORD"
```

`IR_TX_INVERT` (default 1) flips the TX levels because the receiver output is
active-low; set it to 0 if replayed signals don't work.

## Build, flash, monitor

Requires **ESP-IDF v5.1+** exported (`. $IDF_PATH/export.sh`).

```sh
idf.py set-target esp32          # or esp32s3 / esp32c3 — your chip
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor   # find port: ls /dev/ttyUSB* /dev/ttyACM*
```

On boot it connects to WiFi and logs its IP: `got IP: ... open http://<ip>/`.

## Use it

Open `http://<esp-ip>/` in a browser, or use the HTTP API:

| Method & path | Action |
|---------------|--------|
| `GET  /api/slots` | JSON list of stored slot names |
| `POST /api/learn?name=<slot>` | Capture the next remote frame (~12 s window) into `<slot>` |
| `POST /api/send?name=<slot>` | Re-transmit the stored frame |
| `POST /api/delete?name=<slot>` | Delete a slot |

Slot names are max 15 chars. Workflow: set the remote to a desired state
(e.g. cool 22 °C, fan auto) → `learn?name=cool_22` → press the button at the
receiver → later `send?name=cool_22`.

```sh
curl -X POST "http://<esp-ip>/api/learn?name=cool_22"
curl -X POST "http://<esp-ip>/api/send?name=cool_22"
```

## Home Assistant

Each remote state is a slot; wire them up as REST commands:

```yaml
rest_command:
  ac_send:
    url: "http://<esp-ip>/api/send?name={{ slot }}"
    method: POST
# then: service rest_command.ac_send  with  data: { slot: cool_22 }
```

Expose buttons/scripts per slot, or model on/off + a few presets. (A full
climate entity would require decoding the protocol — see below.)

## Notes & limits

- **Raw replay**: each slot is one complete remote state, not a parameterised
  thermostat. AC remotes send full state per frame, so "set 22°" means learning a
  `cool_22` state. Learn one slot per state you care about.
- **Long frames**: stored frames are capped at `IR_FRAME_MAX` (300 symbols).
  Raise it if a frame is truncated.
- **Couldn't be compiled here** (no ESP-IDF on this machine) — expect to tune
  GPIOs, `IR_TX_INVERT`, and carrier duty on real hardware.

## Next steps

- Decode the captured timings into the AC's actual protocol to build a real
  climate/thermostat entity (then a single slot can represent any temp/mode).
- Verify TX range and add more presets.
