# Results, Limitations, and Future Scope

The results below are those documented in the project report for the integrated prototype. Where the v2 firmware differs from the reported prototype, that is noted and detailed in [REPORT_VS_FIRMWARE.md](REPORT_VS_FIRMWARE.md).

## 1. Functional validation (report Table 9.1)

The report states that every requirement in its requirements table was exercised on the integrated instrument. Ten functional tests are listed, all passing:

| Test | Procedure | Reported observation | Result |
|---|---|---|---|
| Recipe execution | Run the two-stage demonstration recipe from the touch screen | Stages ran in order with the programmed ramp/hold times; total time 25 s shown | Pass |
| Spindle speed | Watch live measured speed during each hold | Measured speed tracked the target and stayed steady through each hold | Pass |
| Dynamic dispense | Program 1.0 mL at 2 s into the 500 RPM stage | Liquid dispensed through the needle onto the rotating slide at the set time | Pass |
| Static dispense and retract | Dispense and retract from the dispenser screen with the chuck stopped | Liquid delivered on command; retract drew the plunger back | Pass |
| Vacuum holding | Place a glass slide, switch vacuum on, run the recipe | Slide stayed in place through spin-up, hold, and spin-down | Pass |
| Suction adjustment | Change servo angle from the vacuum screen | Valve moved to the set angle; angle shown on both interfaces | Pass |
| Web console | Join `SPINCOATER` from a phone and open `192.168.4.1` | Console loaded without internet; recipe, live speed, link status, dispenser, and vacuum controlled from the phone | Pass |
| Display–console mirror | Change a setting on one interface | Change appeared on the other interface | Pass |
| Stop | Press STOP during a run (display and web console) | Spindle stopped at once | Pass |
| Shut-down | Hold SHUTDOWN for 1.5 s | Shutdown sequence ran; a short press did nothing | Pass |

**Scope note:** The web-console rows (tests 7–9, and the console half of test 10) refer to the broader prototype described in the report, not to the attached v2 "PLUS" sketches. In the v2 sketches, the same recipe, dispense, vacuum, stop, and shutdown functions are available through the local touchscreen and encoder; there is no Wi-Fi/web-server code. See [REPORT_VS_FIRMWARE.md](REPORT_VS_FIRMWARE.md#22-wi-fi-and-web-console).

## 2. Demonstration recipe

| Stage | RPM | Ramp | Hold | Timed dispense |
|---|---:|---:|---:|---|
| 1 | 500 | 2 s | 5 s | 1.0 mL at 2 s |
| 2 | 3000 | 3 s | 20 s | — |

Total shown run time: **25 seconds**. This recipe is also the default loaded by the v2 firmware.

## 3. Coating trial with PVA and MnO

![Coated MnO on glass substrate](images/mno-coated-slide.png)

*Coated MnO on a glass substrate (report Fig. 9.2).*

The report documents a demonstration coating using polyvinyl alcohol (PVA) and manganese oxide (MnO) solution on a glass substrate:

- Approximately **3 mL** of solution was dispensed onto the substrate.
- Spin coating was performed at **700 RPM** in **two intervals of 60 seconds** each.
- The coating was followed by a **3-minute drying period**, producing a visible thin coating layer on the glass slide.

The report's §9.6 explicitly notes that film thickness, uniformity, and repeatability had **not** been quantitatively measured because a profilometer or reflectometer was not available in that phase. The coating trial demonstrates functional deposition, not metrological film characterisation.

## 4. Cost comparison

The report's bill of materials (Table 7.3) totals **₹30,050** excluding shipping. The report rounds this to about **₹30,000** in its comparison and conclusions.

| Spin coater | Approximate cost (₹) | Prototype cost as share |
|---|---:|---:|
| Delta Scientific, programmable spin coater | 1,20,000 | 25% |
| Apex Instruments, programmable spin coater | 1,52,810 | 20% |
| Spektron Instruments, thin-film coating system | 1,60,000 | 19% |
| Holmarc HO-TH-05LS | 2,97,908 | 10% |
| **Developed smart spin coater** | **30,000–30,050** | — |

According to the report, the prototype costs about one-quarter of the cheapest commercial unit quoted and about one-tenth of the most featured unit quoted, while adding automated dispensing and a built-in control interface. The full component-level breakdown is in [HARDWARE.md](HARDWARE.md#6-component-list-and-material-cost).

## 5. Technology readiness and SDG mapping

The report maps the project to **TRL 6 — technology demonstrated in a relevant environment**, citing an integrated prototype operated in the departmental laboratory and repeatable coating demonstrations. The report's Chapter 12 states that coating trials were repeated on eight slides and that a run log reproduced speed and dispensed volume.

For careful citation, note the report's own caveats in §9.6:

- Speed accuracy had not been checked against an external tachometer across the full range.
- Dispensed volume had not been gravimetrically calibrated for each syringe type.
- Film thickness, uniformity, and repeatability had not been measured with a profilometer/reflectometer.

The report also maps the work to four UN Sustainable Development Goals:

- **SDG 4 — Quality Education:** affordable, visible, modifiable laboratory equipment for teaching embedded systems and thin-film processing.
- **SDG 7 — Affordable and Clean Energy:** low-cost platform for depositing functional oxide films relevant to energy research.
- **SDG 9 — Industry, Innovation and Infrastructure:** local, low-cost instrumentation and open, modifiable design.
- **SDG 12 — Responsible Consumption and Production:** repairable, in-house-manufacturable components and reduced reliance on imported proprietary equipment.

## 6. Known limitations

### Firmware and prototype limitations

- **No Wi-Fi/web console in v2 sketches.** Remote control and display–console mirroring would require adding the network stack to the master and retesting.
- **Recipes are volatile.** The active recipe is held in RAM and resets to the default on reboot. Only dispenser calibration is persistent on the slave.
- **1-second RPM averaging.** At two pulses per revolution, a 1 s sample window has 30 RPM per pulse resolution and limits how fast the closed-loop trim can react. This is a design trade-off visible in the code, not the 10 ms loop described in the report.
- **Open-loop dispenser.** Delivered volume depends on time calibration and assumes a consistent syringe, tubing, and fluid; there is no plunger-position feedback.
- **Stepper drive mismatch with A4988 BOM.** The code generates four phase signals, whereas an A4988 expects step/direction inputs. The hardware must match the code or the driver architecture must be adapted.
- **No hardware emergency stop circuit** is documented. STOP is a firmware command; mains isolation and safety review are outside the firmware.
- **Touch calibration constants are fixed** for the panel/case geometry used during development. A different mounting may require new constants.
- **No persistent run logging.** Telemetry is streamed to the live UI and printed on USB serial; it is not written to storage.
- **Encoder wiring must follow the code**, not the conflicting report table: encoder → slave GPIO18/19/21; master GPIO18/19/21 → display.

### Metrology limitations (from report §9.6)

- No external tachometer verification of speed over the full range.
- No gravimetric per-syringe volume calibration.
- No quantitative thickness, uniformity, or repeatability measurements.
- No long-duration reliability or electrical-safety certification testing.

## 7. Future scope (from report Chapter 10)

1. **Film thickness and uniformity studies** — measure films systematically against spin speed, ramp, concentration, and dispense volume; establish process windows for uniform coatings.
2. **AI-based process optimisation** — use run logs from repeated experiments to fit an empirical or physics-informed model that predicts thickness/sheet resistance and recommends recipe parameters for a target film. The report suggests a dataset on the order of fifty runs and cautions that data-driven models must be retrained after hardware changes.
3. **Thin-film characterisation** — UV-Vis spectroscopy for absorbance, transmittance, and optical band gap; XRD for crystallinity and phase; SEM for surface morphology and coating uniformity.
4. **Dual-mode spin coater and centrifuge** — design an interchangeable rotor that replaces the vacuum chuck with swing-out buckets so the drive/speed/timer platform can also prepare solutions.

Additional near-term engineering work implied by the code/report comparison:

- Add an external tachometer check and tune/validate the PI loop across the full 0–16,000 RPM range.
- Decide on a single stepper driver architecture and update either the BOM or firmware accordingly.
- Add persistent recipe storage, a Wi-Fi/web interface (if required), and run logging to non-volatile storage or a host.
- Add hardware-level motor enable/emergency-stop and mains isolation features for laboratory safety.
