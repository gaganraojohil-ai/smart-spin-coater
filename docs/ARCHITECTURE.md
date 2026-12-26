# Architecture and Control Design

This document describes how the v2 firmware in [`../firmware/`](../firmware/) is structured and how its control loops behave. Values and pin assignments come directly from `Master_SpinCoater.ino` and `Slave_SpinCoater.ino`. For differences from the written project report, see [REPORT_VS_FIRMWARE.md](REPORT_VS_FIRMWARE.md).

## 1. Design goals

1. **Separate user interface from real-time control.** The display and touch work can take milliseconds; motor commutation timing, RPM sampling, and stepper pulse generation must not be blocked by screen redraws or touch sampling.
2. **Make the slave the single source of hardware truth.** All actuators and sensors are attached to the slave. The master sends high-level commands and renders telemetry; it never drives a motor pin directly.
3. **Deterministic, self-checking communication.** Every message has a frame delimiter and XOR checksum. Critical commands are retried until telemetry confirms the slave acted on them.
4. **Safe, predictable motion.** All speed changes outside a recipe are rate-limited. A STOP decelerates at a controlled rate and waits for the measured speed to fall before returning to idle.

## 2. Controller responsibilities

| Function | Master ESP32 | Slave ESP32 |
|---|---|---|
| 4-inch TFT rendering | Yes — custom ILI9488 8-bit parallel driver | — |
| Touch input | Yes — XPT2046 over SPI | — |
| Menu / recipe editor | Yes | — |
| Recipe storage and sync | Holds active recipe in RAM; sends to slave when idle | Holds active recipe in RAM; accepts only from the master |
| Live graph | Yes — renders measured and target RPM | — |
| Rotary encoder | Consumes forwarded position/button events | Reads quadrature encoder in hardware PCNT |
| BLDC ESC drive | — | Yes |
| RPM sensor | — | Yes — TCRT5000 interrupt counter |
| Closed-loop RPM correction | — | Yes — PI trim on ESC gain |
| Vacuum relay and servo | — | Yes |
| Stepper syringe pump | — | Yes — microsecond timer-driven |
| Persistent calibration | — | Yes — ESP32 `Preferences` NVS |
| Status LED | — | Yes — GPIO2, on when not idle |

The two boards communicate over UART2 at **460800 baud, 8N1**, using a compact ASCII protocol documented in [PROTOCOL.md](PROTOCOL.md).

## 3. Boot and lifecycle

### Slave startup

1. Initialize GPIO, serial debug (115200 baud), status LED, and PWM timers.
2. Load stepper calibration from `Preferences` namespace `spincoat` (`sp2` = speed 1–100, `cs` = tenths of a second per mL). Invalid or missing values fall back to speed **56** and **4.8 s/mL**.
3. Attach the ESC and vacuum servo, command the ESC to 1000 µs, and hold for **3000 ms** (`ESC_ARM_MS`) so a standard ESC arms safely.
4. Configure the UART link and RPM interrupt, then print `SLAVE READY` and send an initial telemetry frame.

### Master startup

1. Initialize the parallel TFT bus, touch SPI, and UART link.
2. Run the boot animation, then display the Home screen with the default recipe loaded in RAM.
3. Poll the slave link continuously and send the current recipe whenever the slave is idle and reports a different recipe hash.

### Run completion

When the final recipe stage finishes, the slave enters the stopping state and decelerates to zero. Once stopped, its end reason is `1` (recipe finished). A user-requested stop sets end reason `2`. The master shows the Complete screen, which returns to Home automatically after about 4 seconds.

> Recipes live in master RAM only. After a reboot, the firmware returns to the two-stage default recipe; only the dispenser calibration is persistent in the slave's flash.

## 4. Master application screens

The master is a single-threaded screen state machine with these states:

| Screen | Purpose |
|---|---|
| `SCR_BOOT`, `SCR_HOME` | Boot animation and main dashboard (recipe summary, live RPM, session timer, quick actions) |
| `SCR_MENU`, `SCR_STAGE_EDIT` | Recipe list (up to four stages) and per-stage editor |
| `SCR_KEYPAD` | On-screen numeric entry, also adjustable with the rotary encoder |
| `SCR_VAC`, `SCR_DISPENSE`, `SCR_CALIB` | Vacuum control, manual dispensing, and pump calibration |
| `SCR_SETTINGS` | Manual RPM entry and link diagnostics (present in code; not exposed from the main Home buttons in this revision) |
| `SCR_RUN`, `SCR_COMPLETE` | Live run view with measured/target RPM graph and completion screen |
| `SCR_SHUTDOWN`, `SCR_SLEEP` | Hold-to-shutdown sequence and sleep animation; a tap wakes the display |

The master serializes recipe edits into `RCP,...` frames and sends them to the slave. Run commands use a single pending slot: only one of `GO`, `MAN`, or `STP` is outstanding at a time, retried every 300 ms up to six attempts until telemetry indicates it took effect. Vacuum state, servo angle, and calibration use separate synchronized values with their own retry timers.

### Local-only interface

No Wi-Fi stack, web server, or phone application exists in these v2 sketches. The local 4-inch touchscreen and the rotary encoder are the operator interface. The project report's web-console chapter describes a separate/broader prototype implementation; see [REPORT_VS_FIRMWARE.md](REPORT_VS_FIRMWARE.md).

## 5. Slave state machine

```text
             GO + matching recipe hash
   ST_IDLE ───────────────────────────────► ST_RUN
      ▲  ▲                                    │
      │  │  MAN,<rpm>                         │ final stage duration reached
      │  └──────────────► ST_MANUAL           ▼
      │                       │          ST_STOPPING
      │      STP / decel     │               │ measured RPM < 20
      └───────────────────────┴───────────────┘ or 12 s timeout
```

| State | Value | Behaviour |
|---|---:|---|
| `ST_IDLE` | 0 | ESC at 1000 µs; status LED off; recipe updates accepted |
| `ST_RUN` | 1 | Executes recipe stages, ramps, timed dispenses |
| `ST_MANUAL` | 2 | Holds a direct RPM target using acceleration-limited changes |
| `ST_STOPPING` | 3 | Decelerates to zero and waits for the spindle to stop |

### Command acceptance rules

- `RCP` is accepted only while idle; every field is range-checked before the active recipe is replaced.
- `GO,<hash>` starts a recipe only while idle and only if the hash matches the slave's current recipe. The master checks telemetry and sends `RCP` first when needed.
- `MAN,<rpm>` is accepted while idle or already manual; it starts manual mode from idle.
- `STP` is accepted during run or manual, aborts any active dispense, and begins controlled deceleration.
- `DSP` manual dispensing is allowed while idle or in manual mode. `DSX` aborts dispensing immediately.
- `VAC`, `VSV`, `CAL`, and `CTS` are handled independently of the run state (calibration is stored; test shots are not).

## 6. Spindle motion control

### ESC output

The ESC is driven with a 50 Hz servo signal. Commanded RPM is converted linearly to pulse width:

```text
pulse_us = 1000 + cmdRPM × (2000 − 1000) / 16800
```

The result is clamped to 1000–2000 µs, and any command below 1 RPM outputs the 1000 µs stop/arm signal. `ESC_MAX_RPM` (16800) and `RPM_LIMIT` (16000, the maximum user-selectable speed) are defined separately.

### Recipe timing

- The motion update runs every **20 ms**.
- A stage's ramp is linear from the commanded speed at the start of the stage to the stage target over `rampSec`.
- After `rampSec`, the target is held for the remainder of `durationSec`.
- When `elapsed >= durationSec`, the next stage begins immediately from the current commanded speed; after the last stage the controller transitions to `ST_STOPPING`.
- A timed dispense starts once when stage elapsed time reaches `dispenseAtSec` (if configured with a non-negative time and non-zero volume).

The default two-stage recipe totals 25 seconds (5 s + 20 s).

### Manual and stop ramps

- Manual mode changes commanded RPM at up to **2000 RPM/s**.
- Stopping decreases commanded RPM at **3000 RPM/s**.
- `ST_STOPPING` returns to idle when commanded RPM reaches zero and either measured RPM is below 20 or 12 seconds have elapsed since the stop began.

### Closed-loop RPM correction

The TCRT5000 sensor produces **2 pulses per revolution**. A rising-edge interrupt increments a pulse counter with a **500 µs** debounce. Every **1000 ms**, the slave computes:

```text
measured_rpm = pulses × 60 / (elapsed_seconds × 2)
```

The controller averages commanded RPM over that same sample window. Closed-loop correction is active only while running or in manual mode, only above a 200 RPM commanded average, and only after a complete sample is available.

Let `e = (average_command − measured_rpm) / average_command`, clamped to ±0.5:

```text
integral += 0.40 × e × sample_seconds
integral  = clamp(integral, −0.25, +0.25)
gain      = clamp(1 + integral + 0.25 × e, 0.75, 1.25)
```

While active, the ESC receives `effective_rpm = commanded_rpm × gain`. If the sensor reading falls below 25% of the commanded average, the firmware treats it as a missing/blocked-sensor condition: it decays the integral term by 10% per sample and falls back toward open-loop control rather than driving the gain to saturation.

### Resulting loop characteristics

| Property | Value |
|---|---|
| RPM sample period | 1000 ms |
| Pulses per revolution | 2 |
| Pulse debounce | 500 µs |
| Closed-loop minimum speed | 200 RPM command |
| Proportional term `CL_KP` | 0.25 |
| Integral term `CL_KI` | 0.40 /s |
| Integral clamp `CL_I_MAX` | ±0.25 |
| Total gain clamp | 0.75–1.25 |
| Recipe update interval | 20 ms |
| Telemetry period | 100 ms normally; as fast as 25 ms after button/state events |

> The written project report describes a 10 ms PI loop and 115200-baud link. Those figures do not match the attached v2 sketches; this repository documents the code as written.

## 7. Vacuum subsystem

- **Relay:** GPIO27, active HIGH. The relay switches the mains vacuum motor.
- **Suction servo:** GPIO26, 50 Hz, 500–2400 µs pulse range. Commanded angle `0–180°`; the mechanical linkage adjusts the vacuum motor speed control ("speed knob").
- Commands `VAC,<0|1>` and `VSV,<angle>` are state commands, not edge pulses. Telemetry echoes the applied values so the master can confirm convergence.

The UI exposes a direct ON/OFF button and ±1 / ±10 degree adjustments.

## 8. Stepper syringe pump

### Drive method

The stepper is driven directly from four GPIOs (GPIO32, 33, 22, 23 to driver inputs IN1–IN4). An `esp_timer` periodic callback advances the phase index at an exact microsecond interval independent of `loop()`, UART traffic, RPM sampling, and display work.

- Default sequence: 4-phase **wave drive**, one coil energised at a time.
- Optional compile-time flag `STEPPER_FULLSTEP_2COIL = 1` selects a two-coil full-step sequence.
- At the end of a move the timer stops and all four inputs are driven LOW by default, releasing torque. `STEPPER_HOLD_TORQUE = 1` keeps the final phase energised.

The firmware does not generate step/direction pulses for an A4988; it generates the four phase signals itself.

### Speed and calibration

- UI speed value `1–100` maps linearly to a phase interval of **20000 µs down to 2000 µs** (slowest to fastest).
- Calibration is stored as:
  - speed value `1–100` (default **56**, which maps to about 10 ms per phase step),
  - seconds per millilitre in tenths of a second (`1–600`; default **48** = **4.8 s/mL**).
- Dispense volume is carried in **tenths of a millilitre**: `10` = 1.0 mL, maximum `200` = 20.0 mL.
- Run duration for a volume is:

```text
duration_ms = volume_tenths × seconds_per_ml_tenths × 10
```

For example, 1.0 mL at 4.8 s/mL runs for 4800 ms.

The pump is open-loop timed: it does not measure plunger position. The calibration screen lets the operator run a test shot for the current settings and adjust speed and seconds-per-mL until the delivered volume is correct; pressing **CALIBRATION COMPLETE** saves both values to the slave's NVS.

## 9. Rotary encoder and button

- Encoder lines A/CLK, B/DT and switch SW are connected to the slave on GPIO18, 19, and 21 with internal pull-ups.
- The default build uses the ESP32 **PCNT** peripheral as a hardware quadrature decoder on unit 0. A 4-count detent is credited immediately as one click; idle recentering prevents drift.
- Compile-time fallback paths support an ISR-based decoder or polling.
- The slave tracks cumulative position and button events (`btnSeq` increments; `btnType` 1 = short press, 2 = long press).
- Encoder changes are sent immediately in a compact `K,<pos>,<seq>,<type>` frame rather than waiting for the next full telemetry frame. The master uses this for knobs in every numeric field.

## 10. Communication reliability

- Every frame is `$<payload>*<XX>\n`, where `XX` is the XOR of the ASCII payload bytes.
- Receivers reject frames with a missing `$`/`*`, bad delimiter position, or checksum mismatch.
- Recipe changes are range-checked on the slave before acceptance.
- The master resends its recipe whenever the slave is idle and the slave's reported recipe hash differs.
- Pending `GO`/`MAN`/`STP` commands retry every 300 ms, up to six attempts; `VAC`, `VSV`, and `CAL` retry every 250–300 ms, up to six attempts.
- The master exposes link health through telemetry freshness and disables actions that require a live slave link, showing `NO LINK TO SLAVE`.

## 11. Timing summary

| Task | Location | Period / trigger |
|---|---|---|
| RPM interrupt | Slave | Every rising edge, 500 µs debounce |
| RPM sample + closed-loop update | Slave | 1000 ms |
| Motion command update | Slave | 20 ms |
| Telemetry | Slave | 100 ms; urgent frames ≥ 25 ms |
| Encoder knob frame | Slave | Immediate on change |
| Stepper phase timer | Slave | Calibrated phase interval, µs-resolution |
| Touch sampling | Master | Dedicated polling task; events queued to UI loop |
| Screen refresh | Master | On state change and on live telemetry/UI updates |
