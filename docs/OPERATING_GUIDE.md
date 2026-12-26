# Operating Guide

This guide covers the v2 "PLUS" firmware: the 4-inch touchscreen on the master ESP32 and the rotary encoder on the slave ESP32.

> **Read before powering the machine:** The vacuum motor is mains powered and the spindle can reach high speed. Follow the safety notes in [HARDWARE.md](HARDWARE.md). Keep hands and loose objects away from the chuck at all times. In an emergency, press **STOP** on the touchscreen and then isolate power at the supply; the firmware's STOP command is a controlled deceleration request, not a mechanical safety interlock.

## 1. First-time bring-up

1. Flash the slave and master as described in [`firmware/README.md`](../firmware/README.md).
2. Verify power wiring, common ground, and the crossed UART2 link:
   - Master GPIO17 → Slave GPIO16
   - Master GPIO16 ← Slave GPIO17
3. Leave the spindle output disconnected or the motor mechanically secure for the first test.
4. Power the slave and open its USB serial monitor at 115200 baud. After the 3-second arming delay it should print `SLAVE READY`.
5. Power the master. It should show its boot animation and then the Home screen.
6. Check that the Home screen shows a valid link (no "NO LINK" warning) and a live RPM reading that is near zero when stopped.
7. Connect a safe test load/supply for the ESC and verify direction/speed only with the motor secured. Never hold the chuck by hand to test torque.

## 2. Home screen

The Home screen is the main dashboard. It shows:

- **Current recipe summary:** stage count, total recipe time, and maximum RPM.
- **Live RPM** reported by the slave.
- **Session timer** (run-time minutes:seconds accumulated by the master).
- **Vacuum state** and **link status**.

Main actions:

| Control | Action |
|---|---|
| **START** | Immediately starts the currently loaded recipe |
| **RECIPE** | Opens the recipe menu to view, edit, add, or delete stages |
| **SHUTDOWN** | **Press and hold for 1.5 seconds** to run the shutdown animation; a short tap is ignored |
| **VACUUM** | Opens the vacuum control screen |
| **LIQUID DISPENSER** | Opens the manual dispensing, calibration, and retract screen |

The **rotary encoder** on the slave is active in numeric-entry screens: turn it to change the selected value, press it to confirm/advance, and hold it for the function shown on screen (such as exit). On the Home screen, pressing the knob starts a run.

## 3. Recipe editor

### Opening and navigation

1. From Home, tap **RECIPE**.
2. The menu lists each stage card: RPM, ramp time, duration, and the timed-dispense setting if enabled.
3. Tap a stage card to edit it, or tap **+ ADD STAGE** to append a stage. Up to **four stages** are supported.
4. Tap the **START** button in the top-right corner of the recipe menu to run the displayed recipe.

### Stage fields

Each stage has five parameters:

| Field | Range / notes |
|---|---|
| **RPM** | 0–16000 RPM |
| **RAMP** | Time to ramp from the previous stage's speed to this stage's target; 0–9999 in the selected unit |
| **DURATION** | Total time for this stage, including its ramp; 0–9999 in the selected unit |
| **DISP AT** | Time into the stage at which the dispense event begins; off (`-1`) disables timed dispensing |
| **DISP VOL** | Volume in 0.1 mL units, 0–200 (0–20.0 mL); the keypad label is `SET DISPENSE (0.1 ML)`, so enter `10` for 1.0 mL |

Notes:

- **TIME: SEC / TIME: MIN** switches the display and entry unit for ramp, duration, and dispense time. Times are always transmitted and stored as seconds, so toggling units does not distort an existing recipe.
- In stage edit, the header shows `TURN=CHANGE PRESS=NEXT`. Use the rotary encoder to change the highlighted value and press it to move to the next row; rows can also be selected on the touchscreen.
- Tapping a value opens the numeric keypad. Use the on-screen digits or the encoder, then tap **OK** to commit. **DEL** deletes a digit; **X** / hold exits without applying.
- If a stage's dispense time is later than its duration, the firmware clamps the dispense time to the stage duration.
- **DELETE STAGE** removes the selected stage (the recipe always keeps at least one stage).
- **DONE** saves the edited stage into the master's in-memory recipe and returns to the menu.

The recipe is not stored permanently in the master. After a reboot the firmware returns to the default two-stage recipe. While the slave is idle, the master automatically sends the active recipe over UART and the slave confirms it through the recipe hash.

### Default recipe

| Stage | RPM | Ramp | Duration | Dispense |
|---|---:|---:|---:|---|
| 1 | 500 | 2 s | 5 s | 1.0 mL at 2 s |
| 2 | 3000 | 3 s | 20 s | Off |

Total run time: **25 s**.

## 4. Liquid dispenser and calibration

### Manual dispense and retract

1. From Home, tap **LIQUID DISPENSER**.
2. Tap the **VOLUME** panel and enter a value from **1 to 20 mL**, then tap **OK**.
3. Tap **DISPENSE** to push the plunger forward for that volume.
4. Tap **RETRACT** to draw the plunger back for that volume.
5. The status panel shows `DISPENSING`, remaining time in seconds, or `IDLE` with the current `S/ML` and speed setting.
6. Tap **STOP** to abort a dispense immediately (`DSX`).

Manual dispensing is accepted only while the spindle is idle or in manual mode; it is ignored while a recipe is running.

### Calibration

The syringe pump is time-calibrated: the controller knows how long to drive the stepper per millilitre, not the actual plunger position.

1. From the dispenser screen, tap **CALIBRATE**.
2. Set **STEPPER SPEED (1–100)**: lower is slower, higher is faster.
3. Set **SECONDS FOR 1ML**: the time the pump runs to deliver 1 mL at that speed (displayed to 0.1 s).
4. Tap **TEST SHOT** to run forward for the configured seconds-per-mL time. Measure the liquid delivered.
5. If the pump delivers more than 1 mL, increase the seconds-per-mL value; if it delivers less, decrease it. Adjust speed if needed for smooth, reliable stepping.
6. Repeat the test shot until the delivered volume is 1 mL, then tap **CALIBRATION COMPLETE**. This sends the settings to the slave and saves them in flash.

Defaults after first flash or invalid NVS data: speed **56**, **4.8 s/mL**. The calibration survives power cycles; the test shot itself does not overwrite the saved values.

> Prime the tubing and ensure the syringe is properly seated before calibrating. Air bubbles, tubing compliance, and mechanical backlash will make milli-litre timing inaccurate.

## 5. Vacuum control

1. From Home, tap **VACUUM**.
2. Tap **VACUUM ON / VACUUM OFF** to toggle the mains vacuum relay.
3. Adjust the **MOTOR SPEED KNOB** setting with the four buttons: **−10**, **−1**, **+1**, **+10** degrees (0–180°). The bar and numeric value show the commanded servo angle.
4. Place the substrate on the chuck before turning vacuum on if the process requires suction holding, and confirm it is held before starting a run.

The relay and servo values are synced to the slave and echoed in telemetry. Changing vacuum state does not start a recipe.

## 6. Running a recipe

1. Confirm the substrate is secure, the dispenser is primed, and the tubing/needle is positioned correctly.
2. From Home, tap **START** (or open **RECIPE** and tap its **START** button).
3. The master sends `GO,<recipeHash>` to the slave. The slave checks that its recipe hash matches before starting.
4. The Run screen shows:
   - current state (`RUNNING`, `STOPPING`, or `MANUAL`),
   - measured RPM and target RPM,
   - current stage and remaining stage time,
   - live RPM-versus-time graph with grid and time axis,
   - vacuum, dispense, and link status.
5. The slave executes each stage in order: linear ramp over the configured ramp time, hold at target speed, and a single timed dispense when the stage's dispense time is reached.
6. If the dispense is still running when the recipe ends or **STOP** is pressed, the slave aborts it.
7. Tap **STOP** at any time to begin controlled deceleration (3000 RPM/s). Wait for the Complete screen and the spindle to stop before approaching the chuck.
8. The Complete screen returns to Home automatically after about 4 seconds, or tap it to return sooner.

If the master cannot confirm the start condition (for example, the hash did not match or telemetry stops), it retries the command. If the link is lost, the master displays `NO LINK TO SLAVE`; check the UART wiring and board power.

## 7. Shutdown

1. Finish or stop any run with **STOP**, and wait for the spindle to stop and telemetry to show idle.
2. Turn the vacuum off from the **VACUUM** screen if it is on.
3. Return to **Home** and press and hold **SHUTDOWN** for 1.5 seconds. The on-screen progress bar fills, the shutdown animation plays, and the display enters sleep.
4. Tap anywhere on the touchscreen to wake the interface.
5. Isolate the main power supply using the external switch/disconnect. The firmware sleep mode does not provide mains isolation.

## 8. Quick reference: screens and controls

| Screen | Key controls |
|---|---|
| Home | START, RECIPE, hold SHUTDOWN, VACUUM, LIQUID DISPENSER |
| Recipe menu | START, tap stage to edit, + ADD STAGE, < BACK |
| Stage edit | RPM / RAMP / DURATION / DISP AT / DISP VOL, DELETE STAGE, TIME: SEC/MIN, DONE |
| Keypad | 0–9, ., DEL, OK, X; encoder turn/press/hold |
| Vacuum | VACUUM ON/OFF, −10/−1/+1/+10, < BACK |
| Liquid dispenser | volume 1–20 mL, DISPENSE, RETRACT, STOP, CALIBRATE, < BACK |
| Calibration | stepper speed, seconds for 1 mL, TEST SHOT, STOP, CALIBRATION COMPLETE, < BACK |
| Run | live RPM/graph, STOP; manual-mode −100/+100 and encoder when applicable |
| Complete | tap or wait ~4 s to return Home |

> The source contains a `Settings` screen with an unreachable-from-Home manual-spin control in this revision. It is not needed for normal recipe operation and is retained in code for development.

## 9. Troubleshooting

| Symptom | Checks |
|---|---|
| Master shows **NO LINK TO SLAVE** | Check both boards are powered; verify GPIO17↔GPIO16 cross wiring and common GND; confirm both sketches use `LINK_BAUD 460800`; open slave USB serial and look for `SLAVE READY` |
| Touch is offset or not responding | Confirm XPT2046 pins (12/2/15/34), 3.3 V supply, and touch SPI wiring; recalibrate or replace the affine constants in the master sketch for the panel |
| Encoder turns the wrong way | Set `ENC_REVERSE` to `1` in the slave sketch |
| Motor does not run after START | Confirm the slave is idle and telemetry is live; check ESC power and 1000–2000 µs signal on GPIO25; allow the 3 s arming delay; verify the ESC is armed and not in programming mode |
| Motor spins opposite to expected | Swap any two of the three motor phase leads with power removed, or verify the ESC test direction |
| RPM reads zero or unstable | Check TCRT5000 power and signal on GPIO34; confirm the sensor sees alternating reflective/non-reflective sectors; clean the sensor; ensure 2 pulses per revolution are present |
| Closed-loop speed sits off target | Confirm the sensor produces valid pulses above 200 RPM; the loop intentionally falls back toward open-loop when the sensor reads below 25% of command |
| Timed dispense does not start | Check **DISP AT** is enabled (not off) and **DISP VOL** is greater than zero; confirm dispense time is within the stage duration |
| Dispenser moves the wrong way | Set `DIR_PUSH_FORWARD` to `0` in the slave sketch |
| Dispensed volume is inaccurate | Prime the syringe and tubing, remove backlash, then repeat the calibration test shot; verify tubing is not compliant or leaking |
| Stepper stalls or skips | Lower the stepper speed value (slower moves need more time); verify the driver supply and current limit; check the phase wiring order IN1–IN4 |
| Vacuum relay does not switch | Check GPIO27 and relay active-HIGH wiring; confirm relay supply; mains side must be handled by a qualified person |
| Suction does not change with angle | Verify the servo on GPIO26, its 5 V supply and common ground, and the mechanical linkage to the vacuum speed knob |
| Display is blank or noisy | Check 8-bit parallel data/control wiring, backlight on GPIO27, and 3.3 V display supply; keep parallel wires short |
