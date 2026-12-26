# Hardware, Pinout, and Bill of Materials

This document describes the physical build of the Smart Spin Coater and the pin assignments used by the v2 firmware. The GPIO tables are taken directly from `MASTER PLUS.txt` and `SLAVE PLUS.txt`; they are the reference to use when wiring a board for these sketches.

> **Safety notice:** The prototype uses a **mains-powered vacuum motor** switched by a relay and is intended for supervised laboratory use. Mains wiring, enclosure earthing, fusing, and isolation must be reviewed by a qualified person before the instrument is energised. Keep hands, tools, and loose clothing clear of the chuck and motor during operation.

## 1. System overview

| Block | Main components | Controlled by |
|---|---|---|
| User interface | 4-inch 480 × 320 ILI9488 display, XPT2046 touch panel, rotary encoder with push button | Master (display/touch); encoder read by slave |
| Real-time controller | ESP32-WROOM-32 | Slave |
| Spindle | 5065 BLDC motor, 20 A electronic speed controller, TCRT5000 reflective sensor | Slave |
| Vacuum chuck | Mains vacuum motor, relay, servo-actuated speed control | Slave |
| Liquid dispenser | Stepper motor with lead screw, syringe, PTFE tubing, 4-wire driver inputs | Slave |
| Power | 24 V 10 A switched-mode supply, LM2596 buck converters | External / power distribution |

Figures from the project report are included for context:

![CAD model of the mechanical assembly](images/cad-model.jpg)

*CAD model of the spin coater assembly (report Fig. 8.1).*

![System block diagram](images/system-block-diagram.jpg)

*System block diagram from the report. The v2 firmware implements the local touch UI rather than the Wi-Fi/web path shown in the broader report architecture.*

![Circuit diagram](images/circuit-diagram.jpg)

*Circuit diagram from the report; use the GPIO tables below for wiring the v2 sketches.*

## 2. Master ESP32 pin map

### Display — ILI9488, 8-bit parallel, 480 × 320

| Signal | GPIO | Notes |
|---|---:|---|
| `TFT_CS` | 25 | Display chip select |
| `TFT_DC` | 21 | Data/command select |
| `TFT_RST` | 26 | Hardware reset |
| `TFT_WR` | 22 | Parallel write strobe |
| `TFT_RD` | 23 | Parallel read strobe |
| `TFT_BL` | 27 | Backlight control |
| `TFT_D0` | 4 | Data bit 0 |
| `TFT_D1` | 5 | Data bit 1 |
| `TFT_D2` | 13 | Data bit 2 |
| `TFT_D3` | 14 | Data bit 3 |
| `TFT_D4` | 32 | Data bit 4 |
| `TFT_D5` | 33 | Data bit 5 |
| `TFT_D6` | 18 | Data bit 6 |
| `TFT_D7` | 19 | Data bit 7 |

The v2 master writes directly to the parallel bus using a custom driver; it does not use an SPI TFT library. The data pins are split across two GPIO banks, which the driver handles explicitly.

### Touch — XPT2046 over SPI

| Signal | GPIO | Notes |
|---|---:|---|
| `T_CLK` | 12 | SPI clock (2.5 MHz in code) |
| `T_CS` | 2 | Touch chip select |
| `T_DIN` | 15 | MOSI to touch controller |
| `T_DOUT` | 34 | MISO from touch controller (input-only pin) |

Touch coordinates are converted with affine calibration constants stored in the master sketch. Replace them if a different panel or mounting introduces an offset.

### Master UART link and debug

| Signal | GPIO | Notes |
|---|---:|---|
| `LINK_RX` | 16 | UART2 RX, from slave GPIO17 |
| `LINK_TX` | 17 | UART2 TX, to slave GPIO16 |
| USB serial | — | 115200 baud debug monitor |

## 3. Slave ESP32 pin map

### Motor, vacuum, and sensor

| Signal | GPIO | Notes |
|---|---:|---|
| `PIN_ESC` | 25 | 50 Hz ESC PWM, 1000–2000 µs |
| `PIN_VAC_SERVO` | 26 | Vacuum speed-control servo, 50 Hz, 500–2400 µs |
| `PIN_VAC_RELAY` | 27 | Vacuum relay, active HIGH |
| `PIN_RPM_SENSOR` | 34 | TCRT5000 digital output; input-only pin; rising-edge interrupt |
| `PIN_LED` | 2 | Status LED, on when state is run/manual/stopping |

### Stepper driver

| Signal | GPIO | Driver input |
|---|---:|---|
| `PIN_IN1` | 32 | IN1 |
| `PIN_IN2` | 33 | IN2 |
| `PIN_IN3` | 22 | IN3 |
| `PIN_IN4` | 23 | IN4 |

The v2 firmware drives these four inputs directly with a wave-drive sequence by default. Wire them to a **four-input stepper driver** that accepts phase signals (for example, a ULN2003- or L298N-class driver board suitable for the stepper's voltage and current). The reported bill of materials lists an A4988, which expects STEP/DIR inputs and is therefore not directly compatible with the v2 phase-sequence code; see [REPORT_VS_FIRMWARE.md](REPORT_VS_FIRMWARE.md#25-stepper-dispenser). Match the driver, motor, and supply to each other before applying power.

### Rotary encoder

| Signal | GPIO | Module label | Notes |
|---|---:|---|---|
| `PIN_ENC_CLK` | 18 | SIA / CLK | Quadrature A, internal pull-up |
| `PIN_ENC_DT` | 19 | SIB / DT | Quadrature B, internal pull-up |
| `PIN_ENC_SW` | 21 | SW | Push switch, internal pull-up |
| VCC / GND | 3V3 / GND | — | Encoder supply and ground |

The encoder is connected to the **slave**, not the master. Position and button events are forwarded over UART. This is important because the master uses GPIO18 and GPIO19 for display data bits D6 and D7, and GPIO21 for display D/C.

### Slave UART link and debug

| Signal | GPIO | Notes |
|---|---:|---|
| `LINK_RX` | 16 | UART2 RX, from master GPIO17 |
| `LINK_TX` | 17 | UART2 TX, to master GPIO16 |
| USB serial | — | 115200 baud debug monitor |

## 4. Inter-board wiring

```text
Master ESP32                 Slave ESP32
GPIO17  (TX2)  ───────────►  GPIO16 (RX2)
GPIO16  (RX2)  ◄───────────  GPIO17 (TX2)
GND            ◄───────────►  GND
```

- Both UARTs use 3.3 V logic and **460800 baud, 8N1**.
- A common ground is mandatory for reliable UART signalling.
- Do not connect the two boards' 3.3 V or 5 V rails together unless the power distribution design explicitly supports it; power each board from its own regulated supply and share ground.
- Keep the UART wires short or twisted with ground, especially at 460800 baud.

## 5. Peripheral notes

### BLDC spindle and ESC

- The ESC accepts a standard 50 Hz RC servo signal. The firmware holds 1000 µs for 3 seconds during startup to arm the ESC.
- On the bench, remove the propeller/chuck or secure the motor before testing. Verify the ESC is rated for the 5065 motor and the supply voltage in use.
- The RPM sensor must produce **two pulses per revolution**. Mount the TCRT5000 so reflective and non-reflective sectors on the rotating shaft or chuck alternate past the sensor.
- The interrupt is on the rising edge with a 500 µs debounce; pulses shorter than that are ignored.

### Vacuum system

- The relay input is active HIGH: GPIO27 HIGH energises the relay and turns the vacuum motor on.
- The servo signal is 50 Hz with a 500–2400 µs range. The UI commands an angle from 0 to 180°, mapped to the physical speed-control linkage.
- The servo needs a suitable 5 V supply capable of its stall current; share ground with the slave.
- The vacuum path runs through the hollow chuck shaft to a porous chuck, holding a glass or rigid substrate during spinning.

### Syringe pump

- Use a rigid syringe mount and a straight lead screw. Backlash and tubing compliance affect the delivered volume.
- The default direction flag is `DIR_PUSH_FORWARD = 1`; change it in `Slave_SpinCoater.ino` if forward command retracts the plunger.
- Always run the calibration test shot with water or the actual solution before relying on millilitre settings for a process.
- The pump is time-calibrated and open-loop; it does not have a plunger-position sensor.

### Enclosure and mechanics

The report describes the mechanical parts as 3D printed on a Bambu Lab A1 using PLA+, with regular PLA as support material and Bambu Studio for slicing. Where extra stiffness was required, shafts and bearing features were machined or fitted separately. A 20 mL gastight syringe and PTFE tubing deliver solution through a needle above the chuck.

## 6. Component list and material cost

The table below reproduces the prototype cost list from the project report (Table 7.3). Prices were paid in Bengaluru in 2026 and include taxes but exclude shipping.

| Component | Specification | Qty | Cost (₹) |
|---|---|---:|---:|
| ESP32 development board | ESP32-WROOM-32, 4 MB flash | 2 | 1,200 |
| TFT display module | 4-inch ILI9488 with resistive touch | 1 | 4,000 |
| Brushless motor and ESC | 5065, 270 KV, 20 A ESC | 1 | 5,000 |
| Switched-mode power supply | 24 V, 10 A, enclosed | 1 | 2,000 |
| Stepper and driver | 12 V stepper, A4988, lead screw | 1 | 2,500 |
| Vacuum pump | 240 V AC vacuum motor, −16 kPa | 1 | 2,400 |
| Relay | 2-channel relay board, 240 V rated | 1 | 350 |
| Sensors | LM393 RPM sensor, rotary encoder, buzzer | 1 | 500 |
| Buck converters | LM2596, adjustable | 4 | 900 |
| 3D printing filament | PLA+, 1.75 mm | 5 kg | 6,000 |
| Syringe and fittings | 20 mL gastight syringe, PTFE tubing | 1 | 400 |
| Fasteners and wiring | M3/M4 screws, ferrules, wire loom | 1 | 800 |
| Enclosure and miscellaneous | — | 1 | 4,000 |
| **Total** | | | **30,050** |

Notes:

- The report's bill of materials lists an LM393 RPM sensor and a buzzer; the attached v2 slave sketch is configured for a **TCRT5000** on GPIO34 and does not include buzzer code.
- Report chapters contain alternative descriptions of the motor and stepper hardware (for example, 1400 KV motor or L298N driver in prose, versus 5065/270 KV + 20 A ESC and A4988 in Table 7.3). The firmware is independent of motor KV and drives the pins shown above; verify the actual parts on your bench.
- The cost comparison against commercial spin coaters is summarised in [RESULTS_AND_LIMITATIONS.md](RESULTS_AND_LIMITATIONS.md).
