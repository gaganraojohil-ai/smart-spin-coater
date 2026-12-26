# Smart Spin Coater

**A low-cost, dual-ESP32 programmable spin coater for thin-film deposition.**

[![Platform](https://img.shields.io/badge/platform-ESP32-E7352C?logo=espressif&logoColor=white)](#hardware-at-a-glance)
[![Language](https://img.shields.io/badge/language-C%2B%2B-00599C?logo=cplusplus&logoColor=white)](#firmware)
[![Firmware](https://img.shields.io/badge/firmware-v2%20PLUS-2E7D32)](#firmware)
[![License](https://img.shields.io/badge/license-MIT%20(firmware)-blue)](LICENSE)

![Smart Spin Coater prototype](docs/images/device-overview.jpg)

## Overview

The **Smart Spin Coater** is a complete, low-cost laboratory spin-coating platform developed as a major engineering project at Sir M. Visvesvaraya Institute of Technology, Bengaluru. It combines a closed-loop brushless spindle drive, programmable multi-stage recipes, timed liquid dispensing, vacuum substrate holding, and a 4-inch touch interface in one compact instrument.

The design uses **two ESP32-WROOM-32 controllers**:

- The **Master** manages the touch display, recipe editor, and operator interface.
- The **Slave** performs all real-time hardware control: BLDC/ESC drive, RPM measurement and closed-loop correction, vacuum relay and servo, stepper-driven syringe pump, and rotary-encoder acquisition.

A checksummed UART link connects the two boards, keeping the user interface responsive while the real-time control loop runs independently.

> **Documentation scope:** The firmware in [`firmware/`](firmware/) is the attached **v2 "PLUS"** pair of Arduino sketches and is the authoritative implementation for wiring and operation. The [project report](docs/Smart_Spin_Coater_Project_Report.pdf) documents the wider prototype, including features not present in the v2 sketches (such as a Wi-Fi web console and an SPI display driver). See [Report vs. firmware](docs/REPORT_VS_FIRMWARE.md) before building.

## Key features

- **Dual-microcontroller architecture** — UI processing is isolated from time-critical motor, encoder, and dispenser control.
- **Closed-loop BLDC spindle control** — 50 Hz ESC signal (1000–2000 µs) with feed-forward plus PI RPM correction using a TCRT5000 reflective sensor.
- **Programmable recipes** — up to four stages, each with target RPM, ramp time, hold time, and an optional timed dispense event.
- **Automated liquid dispensing** — stepper-driven syringe pump with calibrated speed and seconds-per-mL settings stored in non-volatile memory; supports timed dispensing during a recipe as well as manual dispense and retract.
- **Vacuum substrate holding** — relay-controlled vacuum motor plus servo-regulated suction angle (0–180°).
- **Local touch UI** — custom-drawn interface on a 480 × 320 ILI9488 display, laid out for a 4-inch 8-bit parallel TFT with XPT2046 resistive touch.
- **Rotary encoder input** — hardware PCNT quadrature decoding on the slave, forwarded to the master for precise value editing.
- **Live run monitoring** — measured RPM, target RPM, remaining stage time, vacuum status, and a live RPM-versus-time graph.
- **Safe shutdown controls** — immediate STOP command with controlled deceleration, and a hold-to-shut-down gesture on the Home screen.
- **Low material cost** — reported prototype material cost of **₹30,050** (excluding shipping), roughly one-quarter of the lowest-priced commercial unit compared in the report.

## System architecture

```mermaid
flowchart LR
    subgraph UI["Master ESP32 — user interface"]
        TFT["ILI9488 4-inch TFT<br/>480 × 320, 8-bit parallel"]
        TOUCH["XPT2046 touch<br/>SPI"]
        MENU["Screens, recipe editor,<br/>telemetry & graph"]
        TOUCH --> MENU
        MENU --> TFT
    end

    subgraph CTRL["Slave ESP32 — real-time control"]
        MCU["State machine,<br/>UART command handler"]
        RPM["TCRT5000 RPM sensor<br/>GPIO34"]
        ENC["Rotary encoder<br/>GPIO18/19/21"]
        ESC["ESC + 5065 BLDC"]
        VAC["Vacuum relay + servo"]
        PUMP["Stepper syringe pump"]
        RPM --> MCU
        ENC --> MCU
        MCU --> ESC
        MCU --> VAC
        MCU --> PUMP
    end

    MENU <-->|"UART2 · 460800 baud<br/>$payload*XOR"| MCU
```

- **Master:** [`firmware/master/Master_SpinCoater.ino`](firmware/master/Master_SpinCoater.ino)
- **Slave:** [`firmware/slave/Slave_SpinCoater.ino`](firmware/slave/Slave_SpinCoater.ino)
- **Protocol reference:** [`docs/PROTOCOL.md`](docs/PROTOCOL.md)
- **Architecture and control details:** [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)

## Hardware at a glance

| Subsystem | Implementation |
|---|---|
| Controllers | 2 × ESP32-WROOM-32 (240 MHz, 4 MB flash) |
| Display | 4-inch 480 × 320 ILI9488 TFT, 8-bit parallel interface |
| Touch | XPT2046 resistive controller on SPI (2.5 MHz) |
| Spindle | 5065 270 KV BLDC motor + 20 A ESC, 50 Hz PWM control |
| Speed feedback | TCRT5000 reflective sensor, 2 pulses per revolution, GPIO34 |
| Closed-loop PI trim | Above 200 RPM command, 0.75–1.25 gain clamp, sensor-fault fallback |
| Vacuum | Relay-switched vacuum motor + servo-driven suction valve |
| Dispensing | 4-wire stepper driver (wave-drive sequence) driving a syringe pump |
| User input | Resistive touch + quadrature rotary encoder with push button |
| Master–slave link | UART2, 460800 baud, 8N1, custom XOR-checksummed ASCII protocol |
| Reported material cost | ₹30,050 (prototype bill of materials, excluding shipping) |

Full pin tables, wiring notes, bill of materials, and safety guidance are in [`docs/HARDWARE.md`](docs/HARDWARE.md).

## Repository layout

```text
smart-spin-coater/
├── README.md
├── LICENSE                         # MIT — applies to firmware source
├── firmware/
│   ├── README.md                   # Build, flash and bring-up notes
│   ├── master/
│   │   └── Master_SpinCoater.ino   # v2 "MASTER PLUS" UI firmware
│   └── slave/
│       └── Slave_SpinCoater.ino    # v2 "SLAVE PLUS" control firmware
└── docs/
    ├── ARCHITECTURE.md             # State machines, control laws, timing
    ├── HARDWARE.md                 # Pinout, wiring, peripherals, BOM
    ├── OPERATING_GUIDE.md          # Setup, recipes, dispensing, shutdown
    ├── PROTOCOL.md                 # UART frame format and command set
    ├── REPORT_VS_FIRMWARE.md       # Reconciliation of report and v2 code
    ├── RESULTS_AND_LIMITATIONS.md  # Validation results, cost, TRL, future work
    ├── COPYRIGHT.md                # Terms for report, images and documents
    ├── Smart_Spin_Coater_Project_Report.pdf
    └── images/                     # Figures extracted from the project report
```

## Firmware and flashing

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/en/software) 2.x (or compatible Arduino CLI setup)
- **ESP32 Arduino core** installed through the Boards Manager
- **ESP32Servo** library by Kevin Harrington (used by the slave sketch)
- Two ESP32-WROOM-32 development boards and USB cables

The master sketch uses only the ESP32 Arduino core, SPI, and its custom parallel display driver — it does **not** require `TFT_eSPI`. The slave requires only `ESP32Servo`; `Preferences` and the ESP32 pulse counter (PCNT) driver are included with the core.

### Steps

1. Open `firmware/slave/Slave_SpinCoater.ino` in Arduino IDE, select **ESP32 Dev Module**, and flash the slave board.
2. Open `firmware/master/Master_SpinCoater.ino`, select **ESP32 Dev Module**, and flash the master board.
3. Power both boards and connect the UART link with **crossed TX/RX** and a **common ground**:
   - Master GPIO17 (TX2) → Slave GPIO16 (RX2)
   - Master GPIO16 (RX2) ← Slave GPIO17 (TX2)
   - Master GND ↔ Slave GND
4. Keep USB serial monitors at **115200 baud** for bring-up logs (this is separate from the 460800-baud inter-board link).
5. Verify the link on the master's Home screen and confirm the slave reports `SLAVE READY` on USB serial after its 3-second ESC arming period.

Detailed bring-up, troubleshooting, and configurable compile-time options are in [`firmware/README.md`](firmware/README.md) and [`docs/OPERATING_GUIDE.md`](docs/OPERATING_GUIDE.md).

> **Safety:** Only connect or modify mains-powered vacuum wiring with qualified supervision. Secure the motor and chuck before applying power, and keep clear of rotating parts during every test.

## Documentation

| Document | What it covers |
|---|---|
| [Architecture](docs/ARCHITECTURE.md) | Dual-MCU responsibilities, state machines, RPM loop, ramps, stepper timer, retries |
| [Hardware](docs/HARDWARE.md) | Board pinouts, UART wiring, peripherals, BOM and material cost, mechanical build notes |
| [Operating guide](docs/OPERATING_GUIDE.md) | Startup, recipes, vacuum, dispensing, calibration, shutdown, troubleshooting |
| [Protocol](docs/PROTOCOL.md) | Frame encoding, checksum, every master/slave message, telemetry fields, recipe hash |
| [Report vs. firmware](docs/REPORT_VS_FIRMWARE.md) | Exact differences between the written report and the attached v2 sketches |
| [Results and limitations](docs/RESULTS_AND_LIMITATIONS.md) | Functional test results, coating trial, cost comparison, TRL, future scope |
| [Project report (PDF)](docs/Smart_Spin_Coater_Project_Report.pdf) | Full 51-page main project report with literature survey, design, testing, and references |

### Report highlights

The following results are documented in the project report for the integrated prototype:

- **Functional validation:** all 10 reported functional tests passed — recipe execution, spindle speed tracking, dynamic dispensing, static dispensing/retract, vacuum holding, suction adjustment, web console operation, display–console mirroring, STOP, and hold-to-shutdown.
- **Demonstration recipe:** 500 RPM for 5 s with 1.0 mL dispensed at 2 s, followed by 3000 RPM for 20 s (25 s total).
- **Coating trial:** PVA and manganese oxide (MnO) solution on glass, spin-coated at 700 RPM in two 60-second intervals using approximately 3 mL, followed by 3 minutes of drying.
- **Cost:** ₹30,050 material cost — about 25% of the Delta Scientific ₹1,20,000 unit and 10% of the Holmarc HO-TH-05LS ₹2,97,908 unit quoted in the report.
- **Maturity:** assessed as **TRL 6** in the report's technology-readiness mapping.

> The report documents the broader prototype, including a Wi-Fi web console that is **not present in the attached v2 firmware**. The v2 sketches in this repository provide local touch-screen and rotary-encoder control of all core machine functions. See [Report vs. firmware](docs/REPORT_VS_FIRMWARE.md) for a transparent side-by-side comparison.

## Default demo recipe

The firmware boots with a two-stage recipe loaded:

| Stage | RPM | Ramp (s) | Hold (s) | Timed dispense |
|---|---:|---:|---:|---|
| 1 | 500 | 2 | 5 | 1.0 mL at 2 s |
| 2 | 3000 | 3 | 20 | — |

Recipes are held in master memory and automatically synchronized to the slave whenever the slave is idle. The slave stores the dispenser calibration (`speed 1–100` and `seconds per mL`) in its `Preferences` NVS partition so calibration survives power cycles. Recipe editing, timed dispense rules, and operating flow are described in [`docs/OPERATING_GUIDE.md`](docs/OPERATING_GUIDE.md).

## Team and acknowledgements

**Project team — Department of Electronics and Communication Engineering, Sir M. Visvesvaraya Institute of Technology, Bengaluru (2026–2027):**

| Member | USN |
|---|---|
| Gagan Rao | 1MV23EC044 |
| Adithya M S | 1MV23EC010 |
| Harsha R | 1MV23EC051 |
| Rajath R | 1MV23EC082 |

**Guide:** Dr. Cyril Robinson Azariah J, Associate Professor, Department of ECE, Sir M. Visvesvaraya Institute of Technology.

## License

- **Firmware source code** in [`firmware/`](firmware/) is released under the [MIT License](LICENSE).
- **Project report, extracted figures, and written documentation** are © 2026 the project authors. They are shared in this repository for reference and academic citation and are not relicensed under MIT. See [`docs/COPYRIGHT.md`](docs/COPYRIGHT.md) for details.
