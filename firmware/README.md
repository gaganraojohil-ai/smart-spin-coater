# Firmware

This folder contains the v2 "PLUS" Arduino sketches for the two ESP32 controllers.

| Path | Board role | Source |
|---|---|---|
| `master/Master_SpinCoater.ino` | Display, touch, menu, recipe editor, live graph | `MASTER PLUS.txt` (v2) |
| `slave/Slave_SpinCoater.ino` | BLDC/ESC, RPM sensing, vacuum, stepper pump, encoder | `SLAVE PLUS.txt` (v2) |

The sketches are self-contained `.ino` files with no shared header. The Arduino IDE requires each sketch to live in a folder matching its `.ino` filename; the folders here already do.

## Requirements

- **Arduino IDE 2.x** (or Arduino CLI with the ESP32 core installed)
- **ESP32 Arduino core** (Espressif Systems) — install through **Boards Manager**
- **ESP32Servo** by Kevin Harrington — install through **Library Manager** (used by the slave)
- Board selection: **ESP32 Dev Module**

The master sketch drives the ILI9488 display through its own parallel-bus routines and talks to the XPT2046 touch controller through the ESP32 SPI library. It does **not** need `TFT_eSPI`, `lvgl`, or any web-server library.

The slave sketch includes `Preferences` and the ESP32 PCNT driver, which are part of the ESP32 Arduino core.

## Flash order

1. Connect the **slave** board by USB and upload `slave/Slave_SpinCoater.ino`.
2. Connect the **master** board by USB and upload `master/Master_SpinCoater.ino`.
3. With both boards on a common ground and the UART link cross-wired, power them together.
4. Open each board's USB serial monitor at **115200 baud** to view debug output.

The inter-board link uses **UART2 at 460800 baud**. USB serial (115200 baud) is independent of that link.

## Link wiring

```text
Master ESP32                                           Slave ESP32
GPIO17 (TX2)  ---------------------------------------> GPIO16 (RX2)
GPIO16 (RX2)  <--------------------------------------- GPIO17 (TX2)
GND           <--------------------------------------> GND
```

The ground connection is mandatory. Both boards use 3.3 V UART logic.

## Bring-up signals

- After reset, the slave prints `SPIN COATER SLAVE v2 - arming ESC...` and waits about 3 seconds before printing `SLAVE READY`. During this time the ESC sees the 1000 µs arming signal.
- The master runs its boot animation and then opens the Home screen.
- If the master does not receive valid telemetry, the link indicator shows as lost and commands are rejected with a "NO LINK TO SLAVE" message.
- The slave's status LED (GPIO2) is on whenever its state is not idle (run, manual, or stopping).

## Compile-time options

All configuration constants are defined near the top of each sketch. The most useful ones are in `Slave_SpinCoater.ino`:

| Constant | Default | Purpose |
|---|---|---|
| `LINK_BAUD` | `460800` | Inter-board UART speed; must match the master |
| `STEPPER_FULLSTEP_2COIL` | `0` | `0` = wave-drive sequence, `1` = two-coil full-step sequence |
| `STEPPER_HOLD_TORQUE` | `0` | `1` keeps stepper coils energised when idle |
| `DIR_PUSH_FORWARD` | `1` | Set to `0` if the plunger moves the wrong way |
| `ESC_MIN_US` / `ESC_MAX_US` | `1000` / `2000` | ESC pulse range |
| `ESC_MAX_RPM` | `16800.0f` | RPM corresponding to the 2000 µs ESC pulse |
| `RPM_LIMIT` | `16000` | Maximum selectable/requested RPM |
| `ACCEL_RPM_PER_S` / `DECEL_RPM_PER_S` | `2000` / `3000` | Manual acceleration and stop deceleration |
| `CL_KP` / `CL_KI` / `CL_I_MAX` | `0.25` / `0.40` / `0.25` | Closed-loop correction terms |
| `CL_MIN_RPM` | `200.0f` | Closed-loop disabled at or below this commanded speed |
| `ENC_REVERSE` | `0` | Set to `1` if clockwise rotation should count negative |
| `ENC_USE_PCNT` | `1` | Use hardware PCNT quadrature decoder (recommended) |

In `Master_SpinCoater.ino`:

| Constant | Default | Purpose |
|---|---|---|
| `LINK_BAUD` | `460800` | Must match the slave |
| `RPM_LIMIT` | `16000` | Must match the slave |
| Touch calibration constants | built in | Panel-specific affine fit; replace if touch coordinates are offset |

## Licence

Firmware in this folder is released under the MIT License. See the repository root `LICENSE` and `docs/COPYRIGHT.md`.
