//SLAVE PLUS

// ============================================================
// SPIN COATER  -  SLAVE ESP32  v2   (all hardware control)
//
//   * BLDC ESC (servo PWM 1000..2000 us) with CLOSED-LOOP RPM trim
//   * Vacuum: relay (on/off) + servo on the speed-pot knob (0..180)
//   * Syringe stepper on IN1..IN4 driver, calibrated (speed + seconds/ml)
//   * TCRT5000 RPM sensor (2 pulses = 1 revolution)
//   * Rotary encoder (polled) - events are forwarded to the master UI
//   * UART link to the master (display) ESP32
//
// LIBRARY NEEDED:  "ESP32Servo"   (Preferences is built into the core)
//
// WIRING  - SAME PIN MAP AS THE PREVIOUS SLAVE (nothing to rewire)
//   (3.3 V logic, common GND with the master is MANDATORY)
//   Master GPIO17 (TX2) -> Slave GPIO16 (RX2)      (wires CROSS)
//   Master GPIO16 (RX2) <- Slave GPIO17 (TX2)
//
//   ESC signal      GPIO25         Vacuum servo  GPIO26 (5 V supply!)
//   Vacuum relay    GPIO27         TCRT5000 DO   GPIO34
//   Stepper driver  IN1/IN2/IN3/IN4 -> GPIO32 / 33 / 22 / 23
//   Encoder  SIA(CLK) -> GPIO18   SIB(DT) -> GPIO19   SW -> GPIO21
//            VCC -> 3V3           GND -> GND
//   Status LED      GPIO2 (on = motor active)
// ============================================================

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include "driver/gpio.h"
#include "driver/pcnt.h"          // ESP32 hardware pulse counter = hardware quadrature decoder
#include "esp_err.h"
#include "esp_timer.h"        // microsecond-accurate periodic timer for the stepper

// ---------------- pins ----------------
#define LINK_RX        16
#define LINK_TX        17
#define LINK_BAUD      460800      // must match the master (was 115200: 4x faster link)

#define PIN_ESC        25
#define PIN_VAC_SERVO  26
#define PIN_VAC_RELAY  27
#define PIN_RPM_SENSOR 34      // TCRT5000 DO; hardware PCNT input (input-only GPIO)
#define PIN_IN1        32
#define PIN_IN2        33
#define PIN_IN3        22
#define PIN_IN4        23
#define PIN_ENC_CLK    18      // module pin SIA
#define PIN_ENC_DT     19      // module pin SIB
#define PIN_ENC_SW     21
#define PIN_LED        2

HardwareSerial &LINK = Serial2;

// Use the exact 4-phase WAVE-DRIVE sequence from the user's tested sketch.
// Step timing is non-blocking so RPM sensing, UART, encoder and safety logic keep running.
#define STEPPER_FULLSTEP_2COIL 0     // 0 = wave drive (your tested sequence), 1 = 2 coils at a time (more torque)
static const uint8_t STEPPER_PHASES[4][4] = {
#if STEPPER_FULLSTEP_2COIL
  {1, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 1},
  {1, 0, 0, 1}
#else
  {1, 0, 0, 0},
  {0, 1, 0, 0},
  {0, 0, 1, 0},
  {0, 0, 0, 1}
#endif
};

// ---------------- tunables ----------------
#define ESC_MIN_US          1000
#define ESC_MAX_US          2000
#define ESC_MAX_RPM         16800.0f   // 2000 us on your table
#define RPM_LIMIT           16000      // user range 0..16000 (master uses the same)
#define ESC_ARM_MS          3000

#define ACCEL_RPM_PER_S     2000.0f
#define DECEL_RPM_PER_S     3000.0f
#define STOP_WAIT_MAX_MS    12000

// ---- RPM sensor (TCRT5000 DO on GPIO34) ----
// Count only RISING edges, matching the simple proven pulse-counting method.
// A 500 us debounce rejects short noise pulses but allows the 1875 us pulse
// interval expected at 16000 RPM when the sensor produces 2 pulses/revolution.
#define DEBOUNCE_US         500UL
#define SAMPLE_MS           1000UL
#define PULSES_PER_REV      2

// ---- closed loop (speed matches what the user entered) ----
#define USE_CLOSED_LOOP     1
#define CL_KP               0.25f      // proportional (fraction of error)
#define CL_KI               0.40f      // integral (fraction / second)
#define CL_I_MAX            0.25f      // max +-25 % correction
#define CL_MIN_RPM          200.0f     // loop is active above this target
#define CL_SENSOR_MIN_FRAC  0.25f      // if sensor reads < 25 % of target -> treat as fault, freeze

#define RELAY_ON_LEVEL      HIGH
#define RELAY_OFF_LEVEL     LOW

#define VAC_SERVO_MIN_US    500
#define VAC_SERVO_MAX_US    2400
#define VAC_ANGLE_DEFAULT   0

// UI speed 1..100 maps to the delay range proven in the user's standalone test:
// speed 1 = 20 ms (slowest), speed 100 = 2 ms (fastest).
// Keep the interval in microseconds so every UI speed increment changes timing.
#define CAL_SPEED_DEFAULT          56
#define CAL_SEC_DEFAULT_TENTHS     48
#define STEPPER_SLOW_DELAY_US      20000UL
#define STEPPER_FAST_DELAY_US      2000UL
#define DIR_PUSH_FORWARD           1    // set 0 if the plunger moves the wrong way
#define STEPPER_HOLD_TORQUE        0    // 1 = keep coils energised when idle

// encoder
#define ENC_REVERSE         0          // set 1 if turning RIGHT lowers values
#define ENC_USE_PCNT        1          // 1 = HARDWARE quadrature decoder (PCNT): no interrupts, no missed edges, no direction flips
#define ENC_PCNT_FILTER     1023       // glitch filter in 80 MHz APB cycles (1023 = 12.8 us), 0 = off
#define ENC_USE_ISR         1          // 1 = interrupts on both lines, 0 = sample in loop()
#define ENC_TRANSITIONS_PER_COUNT 4    // Gray-code transitions per counted click (4 = one full cycle,
                                       // same granularity as the test sketch; use 2 if you must turn
                                       // two clicks to get one count)
#define ENC_RESYNC_MS       300        // knob idle this long -> forget any half-finished click
#define ENC_DEBUG           0          // 1 = print each step on the slave's USB serial (115200)
#define ENC_TRACE           0          // 1 = print the raw A/B transitions of every burst (diagnosis)

// ---------------- recipe ----------------
#define MAX_STAGES 4
// The master stores and transmits all recipe times in SECONDS, regardless of
// whether the UI is showing seconds or minutes. The UI input limit is 9999
// in the selected unit; 9999 minutes = 599940 seconds. Keep this limit in sync
// with the master's SEC/MIN toggle and 0..9999 time-entry range.
#define MAX_STAGE_TIME_SECONDS (9999L * 60L)
struct Stage {
  int rpm;
  int rampSec;            // stored/transmitted in seconds
  int durationSec;        // stored/transmitted in seconds
  int dispenseAtSec;      // stored/transmitted in seconds; -1 = none
  int dispenseTenths;     // 0.1 ml units (max 200 = 20 ml)
};

Stage st[MAX_STAGES] = {
  { 500,  2,  5,  2, 10 },
  { 3000, 3, 20, -1,  0 },
  { 0, 0, 0, -1, 0 },
  { 0, 0, 0, -1, 0 }
};
int stN = 2;

// MUST be identical on master and slave
uint32_t recipeHash()
{
  uint32_t h = (uint32_t)stN;
  for (int i = 0; i < stN; i++)
  {
    h = h * 31u + (uint32_t)st[i].rpm;
    h = h * 31u + (uint32_t)st[i].rampSec;
    h = h * 31u + (uint32_t)st[i].durationSec;
    h = h * 31u + (uint32_t)(st[i].dispenseAtSec + 1);
    h = h * 31u + (uint32_t)st[i].dispenseTenths;
  }
  return h;
}

// ---------------- machine state ----------------
enum { ST_IDLE = 0, ST_RUN = 1, ST_MANUAL = 2, ST_STOPPING = 3 };

int  state = ST_IDLE;
int  endReason = 0;          // 0 none, 1 recipe finished, 2 stopped by user
int  stopReason = 2;
unsigned long stopBeginMs = 0;

int  stageIdx = 0;
unsigned long stageStartMs = 0;
float rampFrom = 0;
bool dispDone = false;

float cmdRPM = 0;            // commanded (ramped) rpm - what the user asked for
int  manualRPM = 1000;

bool vacOn = false;
int  vacAngle = VAC_ANGLE_DEFAULT;

Servo esc;
Servo vacServo;
Preferences prefs;

// encoder / button events (forwarded to the master inside TEL)
volatile int encPos = 0;     // cumulative detent counter
int btnSeq = 0;              // +1 on every button event
int btnType = 0;             // 1 = short press, 2 = long press
volatile bool telUrgent = false;   // full telemetry wanted soon (button / state change)
volatile bool knobDirty = false;   // encoder moved or button event -> send the tiny K frame NOW

// ---------------- measured RPM (rising-edge pulse counter) ----------------
// Keep this ISR intentionally minimal: it only timestamps and counts accepted
// rising edges. Do not validate both HIGH and LOW widths here; that filtering
// can reject real pulses from a TCRT5000 module with an uneven duty cycle.
volatile uint32_t blockCount = 0;
volatile uint32_t lastPulseTimeUs = 0;

void IRAM_ATTR onRpmPulse()
{
  const uint32_t nowUs = (uint32_t)micros();
  const uint32_t sinceLast = nowUs - lastPulseTimeUs; // wrap-safe unsigned subtraction
  if (sinceLast >= DEBOUNCE_US)
  {
    lastPulseTimeUs = nowUs;
    blockCount++;
  }
}

unsigned long lastSampleTime = 0;
uint32_t lastCount = 0;
float cmdAccum = 0.0f;
int   cmdAccumN = 0;
float measRPM = 0.0f;
float windowCmdAvg = 0.0f;
float rpmSampleElapsedSec = 1.0f;
bool  rpmSampleReady = false;
bool  newRpmSample = false;

void updateRPM()
{
  const unsigned long nowMs = millis();
  const unsigned long elapsedMs = (unsigned long)(nowMs - lastSampleTime);
  if (elapsedMs < SAMPLE_MS) return;

  uint32_t count;
  noInterrupts();
  count = blockCount;
  interrupts();

  const uint32_t pulses = (uint32_t)(count - lastCount);
  rpmSampleElapsedSec = elapsedMs / 1000.0f;

  if (rpmSampleElapsedSec > 0.0f)
    measRPM = ((float)pulses * 60.0f) / (rpmSampleElapsedSec * PULSES_PER_REV);
  else
    measRPM = 0.0f;

  windowCmdAvg = (cmdAccumN > 0) ? (cmdAccum / cmdAccumN) : cmdRPM;
  cmdAccum = 0.0f;
  cmdAccumN = 0;

  lastCount = count;
  lastSampleTime = nowMs;
  rpmSampleReady = true;
  newRpmSample = true;

  Serial.printf("RPM SENSOR: pulses=%lu, elapsed=%.3fs, rpm=%.1f\n",
                (unsigned long)pulses, rpmSampleElapsedSec, measRPM);
}

// ---------------- closed loop ----------------
float gInt = 0;              // integral correction (fraction)
float gain = 1.0f;           // multiplies the commanded rpm before the ESC table

void closedLoopReset() { gInt = 0; gain = 1.0f; }

void closedLoopStep()        // called once per new RPM sample
{
#if USE_CLOSED_LOOP
  if (!(state == ST_RUN || state == ST_MANUAL)) return;
  if (!rpmSampleReady) return;                          // wait for first complete 1 s sample
  if (windowCmdAvg < CL_MIN_RPM) return;

  if (measRPM < CL_SENSOR_MIN_FRAC * windowCmdAvg)      // sensor missing / blocked
  {
    gInt *= 0.9f;                                       // fall back to the open-loop table
    gain = 1.0f + gInt;
    return;
  }

  float errFrac = (windowCmdAvg - measRPM) / windowCmdAvg;
  errFrac = constrain(errFrac, -0.5f, 0.5f);

  gInt += CL_KI * errFrac * rpmSampleElapsedSec;
  gInt = constrain(gInt, -CL_I_MAX, CL_I_MAX);
  gain = 1.0f + gInt + CL_KP * errFrac;
  gain = constrain(gain, 0.75f, 1.25f);
#endif
}

// ---------------- vacuum ----------------
void setVacuum(bool on)
{
  vacOn = on;
  digitalWrite(PIN_VAC_RELAY, on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL);
}

void setVacAngle(int a)
{
  vacAngle = constrain(a, 0, 180);
  vacServo.write(vacAngle);
}

// ---------------- stepper / dispensing ----------------
int calSpeed = CAL_SPEED_DEFAULT;              // UI speed 1..100
int calSecTenths = CAL_SEC_DEFAULT_TENTHS;     // seconds for 1 ml, in 0.1 s

// The stepper is driven by an esp_timer periodic timer: the step interval is exact to
// microseconds, independent of loop(), UART, telemetry, encoder and ESC work, and there is
// no task time-slicing (the old busy-wait task only ran every other millisecond, which
// flattened and slowed the 2..20 ms range).
volatile bool dispActive = false;
volatile int  dispDir = 1;
unsigned long dispEndMs = 0;
volatile uint32_t dispStepIntervalUs = 10000UL;  // default 10 ms
int stepIndex = 0;

// Display speed 1 -> 20 ms; display speed 100 -> 2 ms.
// Microsecond mapping preserves a distinct interval for each display value.
uint32_t stepperDelayUsFromSpeed(int speed)
{
  speed = constrain(speed, 1, 100);
  return (uint32_t)map(speed, 1, 100,
                       (long)STEPPER_SLOW_DELAY_US,
                       (long)STEPPER_FAST_DELAY_US);
}

void writeStepperPhase(int index)
{
  digitalWrite(PIN_IN1, STEPPER_PHASES[index][0]);
  digitalWrite(PIN_IN2, STEPPER_PHASES[index][1]);
  digitalWrite(PIN_IN3, STEPPER_PHASES[index][2]);
  digitalWrite(PIN_IN4, STEPPER_PHASES[index][3]);
}

void releaseCoils()
{
#if STEPPER_HOLD_TORQUE
  // Keep the current phase energised when hold torque is requested.
#else
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
#endif
}

static esp_timer_handle_t stepTimer = nullptr;
volatile bool stepTimerRunning = false;
volatile int  stepPhase = 0;

// timer callback (esp_timer task): advance exactly one phase per period
static void stepTimerCb(void *arg)
{
  if (!dispActive) return;                              // loop() stops the timer and frees the coils
  if ((long)(millis() - dispEndMs) >= 0) { dispActive = false; return; }
  stepPhase += (dispDir >= 0) ? 1 : -1;
  if (stepPhase > 3) stepPhase = 0;
  if (stepPhase < 0) stepPhase = 3;
  writeStepperPhase(stepPhase);
}

void stepperTimerStop()
{
  if (stepTimerRunning)
  {
    esp_timer_stop(stepTimer);
    stepTimerRunning = false;
  }
}

void stepperTimerStart(uint32_t intervalUs)
{
  stepperTimerStop();
  if (esp_timer_start_periodic(stepTimer, intervalUs) == ESP_OK) stepTimerRunning = true;
}

void startDispenseRaw(int dir, unsigned long durMs, uint32_t delayUs)
{
  if (dispActive || durMs == 0 || stepTimer == nullptr) return;

  dispDir = (dir > 0) ? 1 : -1;
  if (!DIR_PUSH_FORWARD) dispDir = -dispDir;

  delayUs = constrain((long)delayUs, (long)STEPPER_FAST_DELAY_US, (long)STEPPER_SLOW_DELAY_US);
  dispStepIntervalUs = delayUs;
  dispEndMs = millis() + durMs;
  stepPhase = 0;
  writeStepperPhase(stepPhase);
  dispActive = true;                                    // set before the timer can fire
  stepperTimerStart(delayUs);

  Serial.printf("STEPPER START: dir=%d, interval=%lu us (%.3f ms), target=%lu phase changes/s\n",
                (int)dispDir, (unsigned long)delayUs, delayUs / 1000.0f,
                (unsigned long)(1000000UL / delayUs));
}

// Amount is 0.1 ml units. Dispense duration is based on seconds/ml calibration.
void startDispense(int dir, int tenths)
{
  if (tenths <= 0) return;
  startDispenseRaw(dir,
                   (unsigned long)tenths * (unsigned long)calSecTenths * 10UL,
                   stepperDelayUsFromSpeed(calSpeed));
}

void abortDispense()
{
  dispActive = false;                                   // updateDispense() stops the timer + releases coils
}

void updateDispense()
{
  if (dispActive && (long)(millis() - dispEndMs) >= 0) dispActive = false;
  if (!dispActive && stepTimerRunning)
  {
    stepperTimerStop();
#if !STEPPER_HOLD_TORQUE
    releaseCoils();
#endif
  }
}

void saveCalibration()
{
  prefs.putInt("sp2", calSpeed);
  prefs.putInt("cs", calSecTenths);
}

// ---------------- link ----------------
uint8_t xorSum(const char *s)
{
  uint8_t c = 0;
  while (*s) c ^= (uint8_t)*s++;
  return c;
}

void linkSend(const char *payload)
{
  char out[200];
  int n = snprintf(out, sizeof(out), "$%s*%02X\n", payload, xorSum(payload));
  LINK.write((const uint8_t *)out, n);
}

int splitFields(char *s, char **f, int maxF)
{
  int n = 0;
  f[n++] = s;
  while (*s && n < maxF)
  {
    if (*s == ',') { *s = 0; f[n++] = s + 1; }
    s++;
  }
  return n;
}

void sendTelemetry()
{
  int stg = (stN > 0) ? min(stageIdx, stN - 1) : 0;
  int tgt = 0, rem = 0;

  if (state == ST_RUN)
  {
    tgt = st[stg].rpm;
    float el = (millis() - stageStartMs) / 1000.0f;
    rem = st[stg].durationSec - (int)el;
    if (rem < 0) rem = 0;
  }
  else if (state == ST_MANUAL) tgt = manualRPM;

  int dsec = 0;
  if (dispActive)
  {
    long left = (long)(dispEndMs - millis());
    if (left < 0) left = 0;
    dsec = (int)(left / 100);
  }

  char b[170];
  snprintf(b, sizeof(b), "TEL,%d,%d,%d,%d,%d,%d,%d,%d,%d,%lu,%d,%d,%d,%d,%d,%d,%d",
           state, stg, (int)lroundf(measRPM), tgt, rem,
           vacOn ? 1 : 0, vacAngle, dispActive ? 1 : 0, dsec,
           (unsigned long)recipeHash(), endReason, manualRPM,
           encPos, btnSeq, btnType, calSpeed, calSecTenths);
  linkSend(b);
}

// ---------------- run control ----------------
void startRecipe()
{
  if (state != ST_IDLE || stN < 1) return;
  closedLoopReset();
  state = ST_RUN;
  endReason = 0;
  stageIdx = 0;
  stageStartMs = millis();
  rampFrom = cmdRPM;
  dispDone = false;
}

void startManual(int rpm)
{
  manualRPM = constrain(rpm, 0, RPM_LIMIT);
  if (state == ST_IDLE)
  {
    closedLoopReset();
    state = ST_MANUAL;
    endReason = 0;
  }
}

void beginStop(int reason, bool abortDisp)
{
  if (state != ST_RUN && state != ST_MANUAL) return;
  if (abortDisp) abortDispense();
  stopReason = reason;
  stopBeginMs = millis();
  state = ST_STOPPING;
}

void applyESC()
{
  float eff = cmdRPM;
  if (state != ST_IDLE) eff *= gain;                 // closed-loop correction

  float us = ESC_MIN_US + eff * (ESC_MAX_US - ESC_MIN_US) / ESC_MAX_RPM;
  if (cmdRPM < 1.0f) us = ESC_MIN_US;
  us = constrain(us, (float)ESC_MIN_US, (float)ESC_MAX_US);
  esc.writeMicroseconds((int)us);
}

void updateMotion()
{
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  if (now - lastMs < 20) return;
  float dt = (now - lastMs) / 1000.0f;
  lastMs = now;

  switch (state)
  {
    case ST_RUN:
    {
      Stage &s = st[stageIdx];
      float el = (now - stageStartMs) / 1000.0f;
      float tgt = s.rpm;
      if (s.rampSec > 0 && el < s.rampSec)
        cmdRPM = rampFrom + (tgt - rampFrom) * (el / s.rampSec);
      else
        cmdRPM = tgt;

      if (s.dispenseAtSec >= 0 && !dispDone && el >= s.dispenseAtSec)
      {
        dispDone = true;
        startDispense(+1, s.dispenseTenths);
      }

      if (el >= s.durationSec)
      {
        rampFrom = cmdRPM;
        if (stageIdx + 1 >= stN) beginStop(1, false);
        else { stageIdx++; stageStartMs = now; dispDone = false; }
      }
      break;
    }

    case ST_MANUAL:
    {
      float tgt = manualRPM;
      float step = ACCEL_RPM_PER_S * dt;
      if (cmdRPM < tgt) cmdRPM = min(tgt, cmdRPM + step);
      else              cmdRPM = max(tgt, cmdRPM - step);
      break;
    }

    case ST_STOPPING:
    {
      cmdRPM -= DECEL_RPM_PER_S * dt;
      if (cmdRPM < 0) cmdRPM = 0;
      if (cmdRPM <= 0 && (measRPM < 20 || now - stopBeginMs > STOP_WAIT_MAX_MS))
      {
        state = ST_IDLE;
        endReason = stopReason;
        closedLoopReset();
        applyESC();
        sendTelemetry();
        return;
      }
      break;
    }

    default:
      cmdRPM = 0;
      break;
  }

  cmdAccum += cmdRPM;
  cmdAccumN++;
  applyESC();
}

// ---------------- command parser ----------------
void cmdRecipe(char **f, int n)
{
  if (state != ST_IDLE || n < 2) return;
  int c = atoi(f[1]);
  if (c < 1 || c > MAX_STAGES || n != 2 + 5 * c) return;

  Stage tmp[MAX_STAGES];
  for (int i = 0; i < c; i++)
  {
    int b = 2 + i * 5;
    tmp[i].rpm            = atoi(f[b]);
    tmp[i].rampSec        = atoi(f[b + 1]);
    tmp[i].durationSec    = atoi(f[b + 2]);
    tmp[i].dispenseAtSec  = atoi(f[b + 3]);
    tmp[i].dispenseTenths = atoi(f[b + 4]);
    if (tmp[i].rpm < 0 || tmp[i].rpm > RPM_LIMIT) return;
    // Times arrive from the master in seconds. Accept up to 9999 minutes
    // (599940 seconds) so recipes entered in either UI unit are valid.
    if (tmp[i].rampSec < 0 || tmp[i].rampSec > MAX_STAGE_TIME_SECONDS) return;
    if (tmp[i].durationSec < 0 || tmp[i].durationSec > MAX_STAGE_TIME_SECONDS) return;
    if (tmp[i].dispenseAtSec < -1 || tmp[i].dispenseAtSec > MAX_STAGE_TIME_SECONDS) return;
    if (tmp[i].dispenseTenths < 0 || tmp[i].dispenseTenths > 200) return;
  }
  for (int i = 0; i < c; i++) st[i] = tmp[i];
  stN = c;
}

void handleLine(char *line)
{
  if (line[0] != '$') return;
  char *star = strrchr(line, '*');
  if (!star) return;
  *star = 0;
  uint8_t rx = (uint8_t)strtol(star + 1, NULL, 16);
  char *payload = line + 1;
  if (xorSum(payload) != rx) return;

  char *f[24];
  int n = splitFields(payload, f, 24);

  if (!strcmp(f[0], "RCP")) cmdRecipe(f, n);
  else if (!strcmp(f[0], "GO"))
  {
    if (n >= 2 && state == ST_IDLE &&
        (uint32_t)strtoul(f[1], NULL, 10) == recipeHash())
      startRecipe();
  }
  else if (!strcmp(f[0], "MAN"))
  {
    if (n >= 2 && (state == ST_IDLE || state == ST_MANUAL)) startManual(atoi(f[1]));
  }
  else if (!strcmp(f[0], "STP")) beginStop(2, true);
  else if (!strcmp(f[0], "VAC"))
  {
    if (n >= 2) setVacuum(atoi(f[1]) != 0);
  }
  else if (!strcmp(f[0], "VSV"))
  {
    if (n >= 2) setVacAngle(atoi(f[1]));
  }
  else if (!strcmp(f[0], "DSP"))
  {
    if (n >= 3 && (state == ST_IDLE || state == ST_MANUAL))
      startDispense(atoi(f[1]), constrain(atoi(f[2]), 0, 200));
  }
  else if (!strcmp(f[0], "DSX")) abortDispense();
  else if (!strcmp(f[0], "CAL"))
  {
    if (n >= 3)
    {
      int speed = atoi(f[1]), s = atoi(f[2]);
      if (speed >= 1 && speed <= 100 && s >= 1 && s <= 600)
      {
        calSpeed = speed;
        calSecTenths = s;
        // If a dispense is in progress, apply the new speed immediately too.
        if (dispActive) { dispStepIntervalUs = stepperDelayUsFromSpeed(calSpeed); stepperTimerStart(dispStepIntervalUs); }
        saveCalibration();
        Serial.printf("STEPPER CAL: speed=%d/100, interval=%lu us (%.3f ms), calibration=%d tenths s/ml\n",
                      calSpeed, (unsigned long)stepperDelayUsFromSpeed(calSpeed),
                      stepperDelayUsFromSpeed(calSpeed) / 1000.0f, calSecTenths);
      }
    }
  }
  else if (!strcmp(f[0], "CTS"))      // calibration test shot (not saved)
  {
    if (n >= 3 && (state == ST_IDLE || state == ST_MANUAL))
    {
      int speed = constrain(atoi(f[1]), 1, 100);
      int s = constrain(atoi(f[2]), 1, 600);
      uint32_t delayUs = stepperDelayUsFromSpeed(speed);
      Serial.printf("STEPPER TEST: requested speed=%d/100, interval=%lu us (%.3f ms), target=%lu phase changes/s\n",
                    speed, (unsigned long)delayUs, delayUs / 1000.0f,
                    (unsigned long)(1000000UL / delayUs));
      // A new calibration test replaces the previous test instead of silently
      // being ignored by startDispenseRaw() while the old shot is still active.
      if (dispActive) abortDispense();
      startDispenseRaw(+1, (unsigned long)s * 100UL, delayUs);
    }
  }
  else return;

  sendTelemetry();
}

void linkPoll()
{
  static char buf[200];
  static uint8_t n = 0;
  while (LINK.available())
  {
    char c = LINK.read();
    if (c == '\n')
    {
      buf[n] = 0;
      if (n > 0) handleLine(buf);
      n = 0;
    }
    else if (c != '\r')
    {
      if (n < sizeof(buf) - 1) buf[n++] = c;
      else n = 0;
    }
  }
}

// ---------------- rotary encoder: Gray-code position decoder ----------------
// Every CLK/DT transition is added to a running NET position, so contact bounce
// (+1 then -1) cancels itself. A click is counted THE MOMENT the net movement reaches
// ENC_TRANSITIONS_PER_COUNT transitions - it does not wait for the knob to settle at
// any "rest" level, so slow-rising lines or a different detent position cannot delay it.
//   turn RIGHT (clockwise, as in the test sketch: CLK rises while DT is LOW) -> +1
//   turn LEFT                                                               -> -1
static const DRAM_ATTR int8_t ENC_TBL[16] = { 0,-1, 1, 0,   1, 0, 0,-1,  -1, 0, 0, 1,   0, 1,-1, 0 };

volatile int encAcc = 0;                 // net transitions of the click in progress
volatile uint32_t encLastUs = 0;         // time of the last transition

#if ENC_TRACE
#define TR_N 64
volatile uint32_t trT[TR_N];
volatile uint8_t  trS[TR_N];
volatile uint8_t  trCount = 0;
#endif

void IRAM_ATTR encProcess(int a, int b)
{
  static uint8_t prev = 3;               // CLK=1, DT=1

  uint8_t cur = (uint8_t)((a ? 2 : 0) | (b ? 1 : 0));
  if (cur == prev) return;

  uint32_t now = micros();
  encLastUs = now;
#if ENC_TRACE
  if (trCount < TR_N) { trT[trCount] = now; trS[trCount] = cur; trCount = trCount + 1; }
#endif

  int acc = encAcc + ENC_TBL[(prev << 2) | cur];   // invalid (skipped) transitions add 0
  prev = cur;

  int dir = 0;
  if (acc >= ENC_TRANSITIONS_PER_COUNT)       { dir = +1; acc -= ENC_TRANSITIONS_PER_COUNT; }
  else if (acc <= -ENC_TRANSITIONS_PER_COUNT) { dir = -1; acc += ENC_TRANSITIONS_PER_COUNT; }
  encAcc = acc;
  if (dir == 0) return;

#if ENC_REVERSE
  dir = -dir;
#endif
  encPos = encPos + dir;                 // forwarded to the master in the tiny K frame
  knobDirty = true;
}

// ============================================================
// HARDWARE QUADRATURE DECODER (ESP32 PCNT)  -  ENC_USE_PCNT 1
// The pulse counter counts every CLK/DT edge in silicon, with direction taken from the other
// line, so nothing is missed at any speed and bounce cancels itself (up edge + down edge).
// A detent = 4 counts.  A click is credited at the FIRST quarter-step (same instant feel as
// the test sketch): clicks = round-away-from-zero(q / 4).  When both lines rest high the total
// is snapped to the nearest detent so it can never drift.  No interrupt, no ISR latency.
// ============================================================
#if ENC_USE_PCNT
int32_t encQ = 0;                 // net quarter-steps (sign: right = +)
int     encClk = 0;               // clicks already credited to encPos
int16_t encLastRaw = 0;
uint32_t encIdleSince = 0;

static inline int encClicksOf(int32_t q) { return (q >= 0) ? (int)((q + 3) >> 2) : -(int)((-q + 3) >> 2); }

void encPcntBegin()
{
  pcnt_config_t c = {};
  c.unit = PCNT_UNIT_0;
  c.counter_h_lim = 32767;
  c.counter_l_lim = -32768;

  c.channel = PCNT_CHANNEL_0;                 // CLK edges, direction from DT
  c.pulse_gpio_num = PIN_ENC_CLK;
  c.ctrl_gpio_num  = PIN_ENC_DT;
  c.pos_mode = PCNT_COUNT_DEC;  c.neg_mode = PCNT_COUNT_INC;
  c.lctrl_mode = PCNT_MODE_KEEP; c.hctrl_mode = PCNT_MODE_REVERSE;
  pcnt_unit_config(&c);

  c.channel = PCNT_CHANNEL_1;                 // DT edges, direction from CLK
  c.pulse_gpio_num = PIN_ENC_DT;
  c.ctrl_gpio_num  = PIN_ENC_CLK;
  c.pos_mode = PCNT_COUNT_DEC;  c.neg_mode = PCNT_COUNT_INC;
  c.lctrl_mode = PCNT_MODE_REVERSE; c.hctrl_mode = PCNT_MODE_KEEP;
  pcnt_unit_config(&c);

#if ENC_PCNT_FILTER > 0
  pcnt_set_filter_value(PCNT_UNIT_0, ENC_PCNT_FILTER);
  pcnt_filter_enable(PCNT_UNIT_0);
#endif
  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
  encLastRaw = 0; encQ = 0; encClk = 0; encIdleSince = millis();
}

// call every loop() iteration (microseconds per call)
void encPcntService()
{
  int16_t raw = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &raw);

  if (raw != encLastRaw)
  {
    int16_t delta = (int16_t)(raw - encLastRaw);
    encLastRaw = raw;
    encIdleSince = millis();
#if ENC_REVERSE
    encQ += delta;
#else
    encQ -= delta;                    // falling CLK with DT high = right = +  (same as the test sketch)
#endif
    int nc = encClicksOf(encQ);
    int d = nc - encClk;
    if (d)
    {
      encClk = nc;
      encPos = encPos + d;
      knobDirty = true;
    }
    return;
  }

  // idle at rest: snap to the nearest detent and recentre the hardware counter
  if (millis() - encIdleSince > 60)
  {
    encIdleSince = millis();
    if (digitalRead(PIN_ENC_CLK) && digitalRead(PIN_ENC_DT))
    {
      int32_t r = encQ & 3;                                // 0..3 (two's complement mod 4)
      if (r) { encQ += (r <= 2) ? -r : (4 - r); encClk = encClicksOf(encQ); }   // rebase only
      if (encLastRaw > 8000 || encLastRaw < -8000)
      {
        pcnt_counter_clear(PCNT_UNIT_0);
        encLastRaw = 0;
      }
    }
  }
}
#endif   // ENC_USE_PCNT

// EXACT METHOD OF THE WORKING TEST SKETCH (verified at high speed on these same pins):
//   interrupt on CLK only, act on the FALLING edge, read DT with digitalRead (DT high = right).
//   No lockout, no state machine.  encPos is the running total sent to the master.
volatile int lastCLK = HIGH;

#if ENC_USE_ISR && !ENC_USE_PCNT
void IRAM_ATTR encISR()
{
  int clk = digitalRead(PIN_ENC_CLK);
  if (clk != lastCLK)
  {
    if (clk == LOW)
    {
      int dt = digitalRead(PIN_ENC_DT);
#if ENC_REVERSE
      encPos = encPos + ((dt == HIGH) ? -1 : +1);
#else
      encPos = encPos + ((dt == HIGH) ? +1 : -1);
#endif
      knobDirty = true;
    }
    lastCLK = clk;
  }
}
#endif

// called from loop(): forget half-finished clicks, print the raw trace of a burst
void encHousekeeping()
{
  if (encAcc != 0 && (uint32_t)(micros() - encLastUs) > (uint32_t)ENC_RESYNC_MS * 1000UL)
    encAcc = 0;

#if ENC_TRACE
  if (trCount > 0 && (uint32_t)(micros() - encLastUs) > 300000UL)
  {
    static char tb[1100];
    uint32_t t[TR_N];
    uint8_t st[TR_N];
    noInterrupts();
    uint8_t n = trCount;
    for (uint8_t i = 0; i < n; i++) { t[i] = trT[i]; st[i] = trS[i]; }
    trCount = 0;
    interrupts();

    int p = snprintf(tb, sizeof(tb), "TRACE %d transitions (state = CLK,DT):", n);
    for (uint8_t i = 0; i < n && p < (int)sizeof(tb) - 24; i++)
      p += snprintf(tb + p, sizeof(tb) - p, " +%luus=%d%d", (unsigned long)(t[i] - t[0]), (st[i] >> 1) & 1, st[i] & 1);
    Serial.println(tb);
  }
#endif
}

void pollButton()
{
  static bool lastRaw = HIGH, stable = HIGH, longFired = false;
  static unsigned long lastChange = 0, pressStart = 0;

  bool raw = digitalRead(PIN_ENC_SW);
  if (raw != lastRaw) { lastRaw = raw; lastChange = millis(); }

  if (millis() - lastChange > 30 && raw != stable)
  {
    stable = raw;
    if (stable == LOW) { pressStart = millis(); longFired = false; }
    else if (!longFired)                               // released: short press
    {
      // safety: a press ALWAYS stops a running motor, even if the display is dead
      if (state == ST_RUN || state == ST_MANUAL) beginStop(2, true);
      btnType = 1;
      btnSeq++;
      knobDirty = true;
      telUrgent = true;
    }
  }

  if (stable == LOW && !longFired && millis() - pressStart > 800)
  {
    longFired = true;                                  // long press fires once
    btnType = 2;
    btnSeq++;
    knobDirty = true;
    telUrgent = true;
  }
}

// tiny knob frame:  $K,<encPos>,<btnSeq>,<btnType>*HH   (~18 bytes = ~1.6 ms on the wire)
// cumulative counters, so a lost frame is repaired by the next one
void sendKnob()
{
  char b[40];
  snprintf(b, sizeof(b), "K,%d,%d,%d", (int)encPos, btnSeq, btnType);
  linkSend(b);
}

// ---------------- setup / loop ----------------
void setup()
{
  Serial.begin(115200);

  digitalWrite(PIN_VAC_RELAY, RELAY_OFF_LEVEL);
  pinMode(PIN_VAC_RELAY, OUTPUT);
  digitalWrite(PIN_VAC_RELAY, RELAY_OFF_LEVEL);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  releaseCoils();

  esp_timer_create_args_t stArgs = {};
  stArgs.callback = &stepTimerCb;
  stArgs.name = "stepper";
  stArgs.dispatch_method = ESP_TIMER_TASK;
  esp_err_t stErr = esp_timer_create(&stArgs, &stepTimer);
  Serial.printf("Stepper timer: %s\n", stErr == ESP_OK ? "created" : "FAILED");

  pinMode(PIN_ENC_CLK, INPUT_PULLUP);
  pinMode(PIN_ENC_DT, INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
#if ENC_USE_ISR || ENC_USE_PCNT
#if ENC_USE_PCNT
  encPcntBegin();
#else
  lastCLK = digitalRead(PIN_ENC_CLK);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_CLK), encISR, CHANGE);
#endif
#endif

  pinMode(PIN_RPM_SENSOR, INPUT);
  noInterrupts();
  blockCount = 0;
  lastPulseTimeUs = (uint32_t)micros();
  interrupts();
  attachInterrupt(digitalPinToInterrupt(PIN_RPM_SENSOR), onRpmPulse, RISING);
  lastSampleTime = millis();
  lastCount = 0;
  Serial.printf("RPM rising-edge counter ready: GPIO%d, debounce=%lu us, 2 pulses/rev\n",
                PIN_RPM_SENSOR, (unsigned long)DEBOUNCE_US);

  prefs.begin("spincoat", false);
  calSpeed     = prefs.getInt("sp2", CAL_SPEED_DEFAULT);
  calSecTenths = prefs.getInt("cs", CAL_SEC_DEFAULT_TENTHS);
  if (calSpeed < 1 || calSpeed > 100) calSpeed = CAL_SPEED_DEFAULT;
  if (calSecTenths < 1 || calSecTenths > 600) calSecTenths = CAL_SEC_DEFAULT_TENTHS;

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  esc.setPeriodHertz(50);
  esc.attach(PIN_ESC, ESC_MIN_US, ESC_MAX_US);
  esc.writeMicroseconds(ESC_MIN_US);

  vacServo.setPeriodHertz(50);
  vacServo.attach(PIN_VAC_SERVO, VAC_SERVO_MIN_US, VAC_SERVO_MAX_US);
  setVacAngle(VAC_ANGLE_DEFAULT);

  LINK.setRxBufferSize(512);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  LINK.setTxBufferSize(512);   // non-blocking UART writes (an 80-byte message would block ~7 ms)
#endif
  LINK.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);

  Serial.println("SPIN COATER SLAVE v2 - arming ESC...");
  delay(ESC_ARM_MS);
  noInterrupts();
  blockCount = 0;
  lastPulseTimeUs = (uint32_t)micros();
  interrupts();
  lastCount = 0;
  lastSampleTime = millis();
  Serial.println("SLAVE READY");
  sendTelemetry();
}

void loop()
{
#if ENC_USE_PCNT
  encPcntService();
#endif
  linkPoll();

  // knob first: send immediately, no throttle, no big telemetry frame
  if (knobDirty)
  {
    knobDirty = false;
    sendKnob();
  }
  encHousekeeping();
#if ENC_DEBUG
  static int dbgPos = 0;
  int pNow = encPos;
  if (pNow != dbgPos) { Serial.printf("[%lu ms] ENC %+d  (position %d)\n", millis(), pNow - dbgPos, pNow); dbgPos = pNow; }
#endif
  pollButton();
  updateRPM();

  if (newRpmSample)
  {
    newRpmSample = false;
    closedLoopStep();
  }

  updateMotion();
  updateDispense();

  digitalWrite(PIN_LED, state != ST_IDLE ? HIGH : LOW);

  static unsigned long lastTel = 0;
  unsigned long now = millis();
  if (now - lastTel >= 100 || (telUrgent && now - lastTel >= 25))
  {
    lastTel = now;
    telUrgent = false;
    sendTelemetry();
  }
}
