# Networked IR control of the Blyss AC — plan & notes

Goal: control the AC over the network (Home Assistant) by sending the right IR
commands, using an ESP32. Chosen approach: **ESPHome + Home Assistant**.

## Key facts

- **AC remotes send full state, not button codes.** Each frame carries
  temperature + mode + fan + swing + on/off together. So you can't just replay a
  single "button"; you replay whole states. Libraries like IRremoteESP8266 (~130
  AC protocols) and ESPHome's `climate` IR platforms already encode/decode these.
- **Blyss (Castorama) is a rebrand** — no protocol literally named "blyss". The
  unit is OEM-made (commonly Gree / Midea / TCL / Hisense). We identify the real
  protocol by capturing the remote and letting ESPHome recognize it.
- **The obstacle sensor (AZ-Delivery LM393 module) cannot be used.** It has an IR
  emitter + receiver + potentiometer + LM393 comparator and only measures
  reflected IR intensity; it does NOT demodulate the 38 kHz carrier. Replace it
  with a real 38 kHz receiver.

## Shortcut: check the remote's model number

Look for a sticker on the back / inside the battery compartment of the remote —
codes like `YK-H/531E`, `RG10`, `RG51`, etc. map to a known protocol family far
better than the "Blyss" brand name. Note it down.

## Hardware

| Function | Part | Notes |
|---|---|---|
| Receive (learning/verify) | VS1838B / TSOP38238 (3-pin) | Replaces the obstacle sensor. Needed for Step 1. |
| Transmit (control the AC) | IR LED 940 nm + NPN transistor (2N2222) + ~100 Ω resistor | A bare GPIO can't drive the LED hard enough; transistor gives room range. Needed for Step 3. |

Suggested wiring: receiver OUT → GPIO14; IR-LED (via transistor) → GPIO4.

## Toolchain note

ESPHome is **not** ESP-IDF — it's YAML compiled by the ESPHome tool (easiest as a
Home Assistant add-on, or `esphome` CLI / Docker). The existing `ir-reverse`
ESP-IDF C project is a learning artifact / raw-capture fallback, not the path for
control.

---

## Step 1 — Flash a "learning" node and capture the remote

Needs only the VS1838B receiver (IR LED not required yet).

```yaml
esphome:
  name: ac-ir-learn
esp32:
  board: esp32dev          # set to your actual board

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password

logger:
api:
ota:

remote_receiver:
  pin:
    number: GPIO14          # receiver OUT -> GPIO14
    inverted: true          # VS1838B idles HIGH, pulses LOW
    mode:
      input: true
      pullup: true
  # AC frames are long — bump these so frames aren't cut off:
  buffer_size: 2kb
  memory_blocks: 8
  idle: 25ms
  dump: all                 # try to recognize every known protocol
```

Run `esphome logs ac-ir-learn.yaml` (or watch logs in the HA add-on), point the
remote at the receiver, and press buttons.

## Step 2 — Read what it prints

- **Named protocol** (e.g. `Received Coolix:`, `Received Gree:`, `Received Midea:`)
  → done. Use the matching ESPHome `climate:` platform (Step 3).
- **Only raw dumps** (`Received Raw: 4500, -4400, 560, ...`, no protocol name)
  → unknown variant. Options:
  (a) reverse it into a custom ESPHome component (see Electrolux write-up below), or
  (b) raw record/replay of each full state.
  Save a few raw dumps for analysis.

## Step 3 — Control config (fill in after Step 2)

Skeleton once the protocol is known:

```yaml
remote_transmitter:        # the IR LED
  pin: GPIO4
  carrier_duty_percent: 50%

remote_receiver:           # optional: keep for verifying
  pin:
    number: GPIO14
    inverted: true
    mode: { input: true, pullup: true }
  dump: all

climate:
  - platform: <YOUR_AC_BRAND>   # e.g. coolix / gree / midea / tcl112 / fujitsu_general
    name: "Living Room AC"
    # brand-specific options (supports_heat, sensor, etc.)
```

With the `api:` block, the AC then appears in Home Assistant as a climate entity
automatically.

---

## Next actions

1. Buy a VS1838B / TSOP38238 receiver (and later an IR LED + 2N2222 + resistor).
2. Note the remote's model number.
3. Flash the Step 1 dumper, press buttons, record what the logs say.
4. Report the protocol name (or paste raw dumps) to pick the Step 3 config.

## References

- ESPHome IR Remote Climate platforms — https://esphome.io/components/climate/climate_ir/
- ESPHome remote_receiver / RMT setup — https://esphome.io/guides/setting_up_rmt_devices/
- Reverse-engineering an AC IR protocol for ESPHome (Electrolux example) — https://exploding-kitten.com/2025/05-diy-ir-remote
- IRremoteESP8266 supported protocols — https://github.com/crankyoldgit/IRremoteESP8266/blob/master/SupportedProtocols.md
- ESPHome Midea climate (example) — https://esphome.io/components/climate/midea/
- Custom YK-H/531E ESPHome climate component (generic remote) — https://mazurov.dev/posts/esphome-ykh531e-climate-component/
```
