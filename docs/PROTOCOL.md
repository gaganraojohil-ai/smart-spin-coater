# Master–Slave UART Protocol (v2)

This document is the wire-level reference for the link between the two ESP32 boards in the v2 firmware. It is derived from the `sendCmd`, `handleLinkLine`, `handleLine`, `sendTelemetry`, and `sendKnob` implementations in the sketches.

## 1. Physical and data-link layer

| Parameter | Value |
|---|---|
| Interface | UART2 on both ESP32 boards |
| Pins | Master GPIO17 TX → Slave GPIO16 RX; Master GPIO16 RX ← Slave GPIO17 TX; GND common |
| Baud rate | **460800** (`LINK_BAUD` in both sketches) |
| Format | 8 data bits, no parity, 1 stop bit (8N1) |
| Logic level | 3.3 V |
| Flow control | None |
| Receive buffers | 512 bytes on both boards (set explicitly in code) |
| Max frame buffer | 200 bytes per line in both parsers |

USB serial on each board is a separate debug port running at **115200 baud** and does not carry inter-board protocol traffic.

## 2. Frame format

Every message is a single ASCII line:

```text
$<payload>*<HH>\n
```

- `$` starts the frame (not included in the checksum).
- `<payload>` is a comma-separated ASCII string.
- `*` separates the payload from the checksum.
- `<HH>` is two uppercase hexadecimal digits: the bitwise XOR of every byte in `<payload>`.
- `\n` terminates the frame. A `\r` before `\n` is ignored by the parser.

If the checksum does not match, or the `*` or `$` delimiter is missing, the receiver silently ignores the frame.

### Checksum example

```text
payload: STP
XOR:     0x53 ^ 0x54 ^ 0x50 = 0x57
frame:   $STP*57\n
```

More examples (all verified against the firmware's XOR rule):

| Frame | Meaning |
|---|---|
| `$GO,12345*15\n` | Start recipe whose hash is 12345 |
| `$RCP,1,500,2,5,2,10*71\n` | One-stage recipe: 500 RPM, 2 s ramp, 5 s hold, 1.0 mL at 2 s |
| `$VAC,1*49\n` | Turn vacuum relay on |
| `$VSV,90*76\n` | Set vacuum servo angle to 90° |
| `$DSP,1,10*77\n` | Dispense 1.0 mL |
| `$DSP,-1,10*5A\n` | Retract 1.0 mL |
| `$DSX*4F\n` | Stop dispensing immediately |

## 3. Master → slave commands

All numeric fields are signed or unsigned decimal integers; no spaces are used.

### `RCP` — load recipe

```text
RCP,<stageCount>,<rpm>,<rampSec>,<durationSec>,<dispenseAtSec>,<dispenseTenths>,...
```

- **Accepted only when the slave is idle** (`state == 0`) and the field count matches `2 + 5 × stageCount`.
- `stageCount`: 1–4.
- Five fields repeat for each stage, in order:
  1. `rpm` — 0 to 16000
  2. `rampSec` — 0 to 599940 seconds
  3. `durationSec` — 0 to 599940 seconds
  4. `dispenseAtSec` — `-1` (no dispense) or 0 to 599940 seconds
  5. `dispenseTenths` — 0 to 200 (0.1 mL units; 200 = 20.0 mL)
- All fields are validated before the recipe is committed. Invalid recipes are ignored without changing the previous recipe.
- The master normally keeps the slave's recipe synchronized automatically whenever the slave is idle and the reported `rv` hash differs.

### `GO` — start recipe

```text
GO,<recipeHash>
```

- Accepted only when the slave is idle **and** `<recipeHash>` equals the hash of the recipe currently held by the slave.
- On acceptance: state becomes running (`1`), stage index resets to 0, active dispense is cleared, closed-loop correction resets, and ramping starts from the current commanded RPM.
- If the hash does not match, the slave ignores the command. The master sends the recipe first when it detects a mismatch.

### `MAN` — direct/manual speed

```text
MAN,<rpm>
```

- `rpm`: 0 to 16000.
- Accepted when idle or already in manual mode. Entering manual mode from idle resets closed-loop correction; subsequent `MAN` commands update the target.
- Ignored while a recipe is running or stopping.

### `STP` — stop

```text
STP
```

- Accepted during run or manual mode. Aborts any active dispense, enters the stopping state (`3`), and decelerates at 3000 RPM/s.
- End reason becomes `2` (stopped by user) once idle.

### `VAC` — vacuum relay

```text
VAC,<0|1>
```

- `0` = vacuum off, `1` = vacuum on. Applied immediately (relay GPIO27) regardless of run state. The master syncs this value until telemetry reports it.

### `VSV` — vacuum servo angle

```text
VSV,<angle>
```

- `angle`: 0 to 180 degrees (clamped on the slave). Applied immediately to the vacuum servo on GPIO26.

### `DSP` — dispense or retract

```text
DSP,<dir>,<tenths>
```

- Accepted only when idle or in manual mode.
- `dir`: positive value = dispense (plunger push), negative value = retract.
- `tenths`: 0 to 200 in 0.1 mL units (clamped on the slave; 0 does nothing).
- Run duration is derived from the stored calibration: `duration_ms = tenths × calSecTenths × 10`, and phase interval comes from `calSpeed`.
- A new dispense request while one is active is ignored; send `DSX` first to stop the current move. In a recipe run, timed dispensing is started by the slave itself rather than by `DSP`.

### `DSX` — abort dispense

```text
DSX
```

Stops an active dispense/retract immediately and releases the stepper coils when the timer stops (unless hold-torque mode is compiled in).

### `CAL` — set and save dispenser calibration

```text
CAL,<speed>,<secTenths>
```

- `speed`: 1 to 100 (maps to 20000–2000 µs per stepper phase step).
- `secTenths`: 1 to 600 (tenths of a second required to dispense 1 mL; 48 = 4.8 s/mL).
- If valid, the slave updates its calibration, writes both values to NVS (`Preferences` namespace `spincoat`, keys `sp2` and `cs`), and applies the new step interval immediately if a dispense is in progress.
- Invalid values are ignored.

### `CTS` — calibration test shot (not saved)

```text
CTS,<speed>,<secTenths>
```

- Accepted when idle or in manual mode.
- `speed`: clamped to 1–100; `secTenths`: clamped to 1–600.
- Runs raw forward dispensing using the requested speed and duration (`secTenths × 100 ms`) **without** modifying the stored calibration.
- If another dispense is active, it is aborted first.

## 4. Slave → master messages

### `TEL` — full telemetry frame

```text
TEL,state,stage,rpm,tgt,rem,vac,ang,disp,dsec,rv,end,man,encPos,btnSeq,btnType,calSpeed,calSec
```

The frame has 18 comma-separated fields including `TEL`. The master requires at least 18 fields and commits the whole frame atomically under a critical section.

| # | Field | Type / range | Meaning |
|---:|---|---|---|
| 1 | `state` | 0–3 | 0 idle, 1 running recipe, 2 manual, 3 stopping |
| 2 | `stage` | 0–3 | Current stage index (zero-based; clamped to valid recipe range) |
| 3 | `rpm` | integer | Measured spindle RPM, rounded from the last 1 s sample |
| 4 | `tgt` | integer | Target RPM: active stage target in run, manual target in manual, 0 otherwise |
| 5 | `rem` | seconds | Remaining hold time in the current stage during a run; 0 otherwise |
| 6 | `vac` | 0/1 | Applied vacuum relay state |
| 7 | `ang` | 0–180 | Applied vacuum servo angle |
| 8 | `disp` | 0/1 | Dispense active flag |
| 9 | `dsec` | tenths of s | Remaining dispense/retract time in 0.1 s units (0 when inactive) |
| 10 | `rv` | uint32 | Recipe hash of the recipe currently held by the slave |
| 11 | `end` | 0–2 | End reason: 0 none, 1 recipe finished, 2 stopped by user |
| 12 | `man` | RPM | Manual-mode target RPM |
| 13 | `encPos` | signed integer | Cumulative encoder click position |
| 14 | `btnSeq` | integer | Encoder button event counter (increments on each press) |
| 15 | `btnType` | 0–2 | Latest button event: 1 short press, 2 long press |
| 16 | `calSpeed` | 1–100 | Saved dispenser speed setting |
| 17 | `calSec` | 1–600 | Saved dispenser seconds-per-mL in tenths of a second |

Example (values illustrative):

```text
$TEL,1,0,498,500,3,1,90,1,9,3457242189,0,0,14,2,1,56,48*HH\n
```

### `K` — immediate knob/button frame

```text
K,encPos,btnSeq,btnType
```

- Sent immediately whenever the encoder position changes or a button event occurs, without waiting for the next telemetry slot.
- Fields have the same meaning as `encPos`, `btnSeq`, and `btnType` in `TEL`.
- The master requires at least four fields.

## 5. Cadence and synchronization

### Telemetry rate

- Full `TEL` frames are sent every **100 ms** (10 Hz) in normal operation.
- After an urgent event (for example state change or button event), `telUrgent` allows a frame after **25 ms**.
- `K` frames are sent immediately on encoder movement or button press.

### Recipe hash

Both sketches compute the same 32-bit hash with unsigned wrap-around:

```c
uint32_t h = stageCount;
for (int i = 0; i < stageCount; i++) {
    h = h * 31u + (uint32_t)stages[i].rpm;
    h = h * 31u + (uint32_t)stages[i].rampSec;
    h = h * 31u + (uint32_t)stages[i].durationSec;
    h = h * 31u + (uint32_t)(stages[i].dispenseAtSec + 1);
    h = h * 31u + (uint32_t)stages[i].dispenseTenths;
}
```

The default two-stage recipe hashes to `3457242189`, so a correctly formed start frame for it is:

```text
$GO,3457242189*25\n
```

### Recipe synchronization

While the slave is idle and no pending run command is outstanding, the master compares `tel.rv` with its own recipe hash. If they differ, it sends `RCP,...` at most once every 400 ms until the hashes match.

### Acknowledged control commands

| Pending command | Master considers it acknowledged when |
|---|---|
| `GO,<hash>` | Telemetry `state == 1` |
| `MAN,<rpm>` | Telemetry `state == 2` and `man == <rpm>` |
| `STP` | Telemetry `state == 0` or `state == 3` |

- Retries occur every **300 ms**, up to **6 attempts**.
- Only one of `GO`, `MAN`, or `STP` can be pending at a time.

### Synchronized settings

| Value | Command | Acknowledged when | Retry |
|---|---|---|---|
| Vacuum relay | `VAC,<want>` | `tel.vac == want` | Every 250 ms, max 6 attempts |
| Vacuum angle | `VSV,<want>` | `tel.ang == want` | Every 250 ms, max 6 attempts |
| Calibration | `CAL,<speed>,<sec>` | `tel.calSpeed == speed` and `tel.calSec == sec` | Every 300 ms, max 6 attempts |

## 6. Typical transaction sequence

1. After reset, the slave sends `TEL` with `state=0` and its default recipe hash.
2. If the master's recipe differs, it sends `RCP,...`. The slave stores it if idle and valid.
3. Master presses **START**: it sends `GO,<hash>` (and resends `RCP` first if telemetry still shows a mismatch).
4. Slave enters `ST_RUN`; telemetry changes to `state=1` and begins reporting live `rpm`, `tgt`, and `rem`.
5. Timed dispense is triggered internally by the slave at the configured stage time; `disp=1` and `dsec` count down in telemetry.
6. At the end of the final stage, the slave enters `ST_STOPPING` (`state=3`), decelerates, then returns to `state=0` with `end=1`.
7. If the operator presses **STOP**, the master sends `STP`; the slave aborts any dispense, decelerates, and finishes with `state=0`, `end=2`.

## 7. Implementation notes

- The master generates all commands through `sendCmd(payload)`, which computes the checksum and appends `\n`.
- The slave uses the same framing helper, `linkSend(payload)`.
- Receivers parse up to 24 comma-separated fields on an in-place mutable buffer.
- The parser is deliberately strict on the frame start `$` and the final `*HH`, but tolerant of `\r`.
- The slave ignores `RCP` while not idle and ignores `GO` unless idle and the hash matches, preventing an accidental mid-run recipe change or start.
- The link has no encryption or authentication; it is intended for two directly wired boards inside the same enclosure. Do not expose it to external networks.
