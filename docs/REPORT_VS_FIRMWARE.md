# Report vs. Firmware: Reconciliation Notes

The written project report and the attached v2 "PLUS" sketches describe the same spin-coater project at different levels and, in several places, different implementation revisions. This page records the differences explicitly so that anyone rebuilding, reviewing, or citing the work knows which source to follow.

**For building and operating the boards, the sketches in [`../firmware/`](../firmware/) are authoritative.** The report remains the authoritative description of the broader prototype's motivation, literature review, mechanical design, test results, cost comparison, and TRL/SDG mapping.

## 1. Quick comparison

| Topic | v2 firmware in this repository | Project report |
|---|---|---|
| Inter-board UART speed | **460800 baud** on both sketches | States 115200 baud (§9.8, §7.9) |
| Display interface | **8-bit parallel** ILI9488 driven by custom code on 16 GPIOs | Table 7.1/7.2 lists parallel signals, while §7.9 says the display is driven through `TFT_eSPI` (an SPI library) and Table 7.1 calls the display SPI |
| Display library | None beyond Arduino core/SPI | `TFT_eSPI` mentioned in software environment (§7.9) |
| Wi-Fi / web console | **Absent.** No Wi-Fi, web server, WebSocket, or HTML code exists in either v2 sketch | §7.10, §9.4 and Table 9.1 describe a `SPINCOATER` soft AP, web console at `192.168.4.1`, ports 80/81 and Pass tests for it |
| Master UI | Local 4-inch touchscreen + rotary encoder mounted on slave, events forwarded over UART | Report describes touch display and web console; Table 7.2 lists the encoder under Master GPIO18/19/21, which conflicts with the master's TFT data/control use of those pins |
| Wi-Fi on master | Not configured at all | Table 7.1 lists Network role "Soft access point and web server" |
| RPM sensor | **TCRT5000** on slave GPIO34, 2 pulses/rev, rising-edge interrupt, 500 µs debounce | BOM/Table 7.2 call it an LM393 sensor (reflective/IR sensor modules are often pin-compatible); architecture descriptions vary between phrases |
| RPM sample / loop timing | **1000 ms** RPM sample window; 20 ms motion update; closed-loop PI trim applied per sample | §9.8 states the PI loop with feed-forward runs every **10 ms** |
| BLDC and ESC | Firmware uses a generic 50 Hz ESC output with `ESC_MAX_RPM = 16800` at 2000 µs and `RPM_LIMIT = 16000` | BOM Table 7.3: 5065, 270 KV, 20 A ESC; §7.3 prose also describes a 1400 KV motor |
| Stepper drive | 4 GPIO phase inputs (IN1–IN4, GPIO32/33/22/23), default wave-drive sequence, timer-paced | BOM Table 7.3: 12 V stepper, A4988, lead screw; §9.8 also mentions an L298N and NEMA 17. The v2 sketch does **not** generate STEP/DIR pulses for an A4988 |
| Dispenser metering | Time-based open-loop: calibrated speed 1–100 and seconds-per-mL, stored in slave NVS | Describes a calibrated syringe pump; no conflicting calibration detail |
| Recipe persistence | Recipes held in master/slave RAM; default two-stage recipe restored on reboot | Report describes programmed recipes; it does not clearly specify non-volatile recipe storage |
| Calibration persistence | Stored in slave NVS (`Preferences`, namespace `spincoat`, keys `sp2`, `cs`) | Preferences library mentioned in §7.9 |
| Recipe limits | Up to 4 stages; each stage has RPM, ramp seconds, duration seconds, optional dispense time, dispense volume up to 200 tenths (20.0 mL) | Up to four stages described |
| Default recipe | 500 RPM / 2 s ramp / 5 s hold / 1.0 mL at 2 s, then 3000 RPM / 3 s ramp / 20 s hold | Matches the two-stage demonstration recipe described in the results |
| Buzzer | Not present in v2 code | Included in BOM sensor line |
| Report PDF in this repo | — | Main report content, **51 pages** (printed page numbers through References). External similarity-check annex and duplicate appendix pages (original PDF pages 52–58) are omitted |

## 2. Topic-by-topic notes

### 2.1 Display and graphics

- The v2 **master** sketch implements its own parallel-bus ILI9488 driver using GPIOs 4, 5, 13, 14, 32, 33, 18, 19 for D0–D7 and GPIOs 25, 21, 26, 22, 23, 27 for CS, DC, RST, WR, RD, BL.
- It renders all screens, buttons, menus, and live graphs directly. It does not include or configure `TFT_eSPI`.
- The **touch** controller is XPT2046 on SPI pins CLK 12, CS 2, DIN 15, DOUT 34, clocked at 2.5 MHz in code, with fixed calibration coefficients in the sketch.
- The report's Fig. 8.1/CAD image, device overview, and touch UI layout image are extracted unchanged under `docs/images/` as report figures. The `touch-ui.jpg` image is the report's UI layout concept; the actual firmware screens are generated in code and may differ visually.

### 2.2 Wi-Fi and web console

- The report's Chapter 7.10 and results Table 9.1 describe an ESP32 soft access point named `SPINCOATER`, a web page served at `192.168.4.1`, a WebSocket service, and web-based control/telemetry mirroring.
- **None of that is present in `MASTER PLUS.txt` or `SLAVE PLUS.txt`.** A search of both sketches finds no Wi-Fi include, no web-server class, no HTML, and no socket code. The master's only external interfaces are the display bus, touch SPI, UART2, and USB serial.
- The report's web-console screenshot (`docs/images/web-console.jpg`) and the functional test rows concerning the web console are therefore presented as report-documented results of the broader prototype, not as features reproducible from this firmware snapshot.
- The same applies to the report's statement that the system records or logs every run for later analysis: v2 streams telemetry to the master's live UI and prints debug lines on USB serial; it does not write a persistent run log.

### 2.3 Rotary encoder pin conflict in report Table 7.2

- Report Table 7.2 lists a "Rotary Encoder CLK/DT/SW" on Master GPIO18/19/21 while also assigning Master GPIO18/19 to TFT D6/D7 and GPIO21 to TFT DC. Those assignments cannot coexist.
- The v2 sketches resolve this cleanly: **the encoder is wired to the slave** on GPIO18/19/21, and the master uses GPIO18/19/21 only for the display. Encoder clicks and button events reach the master through the `TEL` and `K` frames.

### 2.4 Motor and closed-loop speed control

- The v2 slave's ESC control is independent of the motor's KV rating: it maps requested RPM linearly onto a 1000–2000 µs ESC signal using `ESC_MAX_RPM = 16800`, then trims the effective command with a PI correction computed from measured RPM.
- The measured RPM comes from a 1-second pulse count (`SAMPLE_MS = 1000`) using 2 pulses/revolution. This differs from the report's "every 10 ms" description; at 2 pulses/rev, a 1-second window gives one-pulse resolution of 30 RPM, which is the loop design used by the sketch.
- Closed-loop correction is disabled below a 200 RPM commanded average. Its total gain is limited to 0.75–1.25 (±25%). If measured RPM is below 25% of commanded RPM, the loop treats the sensor as missing and decays toward open-loop operation.
- Manual acceleration is 2000 RPM/s; stop deceleration is 3000 RPM/s. The report gives no conflicting values for these in the sections reviewed.
- A report phrase in Chapter 9.8 calls the sensor an "LM393 rpm sensor"; the BOM likewise says LM393. The v2 firmware comments and GPIO configuration target a **TCRT5000**-style reflective sensor module with a digital output on GPIO34. Verify your actual sensor's output polarity and supply before connecting.

### 2.5 Stepper dispenser

- The v2 firmware does not implement step/direction generation for an A4988. It directly sequences four GPIO outputs (`IN1`–`IN4`) with an `esp_timer` callback.
- This is consistent with a four-input stepper driver or driver board that accepts phase inputs; it is not compatible with an A4988 carrier unless additional pulse-generation hardware/firmware is added. Rebuilders should follow the pin table in [HARDWARE.md](HARDWARE.md) and use the actual four-input driver in their build, or adapt the firmware if they wish to use a STEP/DIR driver.
- Volume is computed from time and the saved calibration (default 4.8 s per mL at speed 56). The pump has no plunger feedback, unlike a closed-loop syringe drive.

### 2.6 Report PDF pagination

The repository PDF is the **main project report**:

- 51 pages, titled *Design and Development of a Low-Cost Smart Spin Coater*, Department of ECE, Sir M. Visvesvaraya Institute of Technology, academic year 2026–2027.
- The original 58-page PDF's final seven pages contained an external similarity-check report (submission ID 7687259, 8% similarity, author listed as "Gagan and 3 people", matched-source list). Those administrative pages are not part of the technical report and are omitted from this repository copy.
- The extracted figures in `docs/images/` cover the system block diagram, circuit diagram, BLDC and vacuum motors, touch UI layout, CAD model, prototype overview, coated MnO slide, web console screenshot, and two supporting images.

## 3. Guidance for citing or extending the project

- When describing what the **code in this repository** does, follow the firmware and [ARCHITECTURE.md](ARCHITECTURE.md).
- When citing the **project outcomes, literature review, mechanical design, cost, TRL, or SDG discussion**, cite the [project report](Smart_Spin_Coater_Project_Report.pdf).
- If the web console or a persistent run log is needed for future work, it must be added to the master firmware (or recovered from the earlier prototype revision) and tested; it should not be assumed to exist in this v2 snapshot.
- Any future hardware revision should first eliminate the report/code mismatches around display interface, encoder board, RPM sensor type, stepper driver type, and UART baud rate, then update this document.
