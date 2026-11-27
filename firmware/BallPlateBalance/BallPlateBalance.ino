// Ball & Plate — balancing firmware for Arduino UNO + PCA9685 (written with Claude, 2026-11-23)
//
// Compatible with the BP05 protocol of the earlier plate-calibration firmware:
// same EEPROM layout (centre saved with magic 0xB505) and same commands, so the
// calibration panel keeps working.
//
// New: "ARM DIRECT" mode for balancing.
//  - The SET command is applied to the PCA9685 AT ONCE (not at the next tick).
//  - No slow ramp: maximum step of DIRECT_STEP us per 20 ms tick,
//    comparable to the MG996R servo's own speed.
//  - Excursion limited to +-DIRECT_LIMIT us around the EEPROM centre.
//  - Two-level watchdog: with no commands for HOLD_TIMEOUT ms the plate returns
//    to the centre (level); after OFF_TIMEOUT ms the outputs are switched off.
//  - Compact answer to every SET: "A <us0> <us1>" with the applied pulse widths.
//
// Protocol (ASCII lines, 115200 baud). Always starts DISARMED.
//  HELLO, ARM, ARM FAST, ARM DIRECT, STOP, KEEP, SET <us0> <us1>, SAVE, CENTER, DIAG
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <EEPROM.h>
#include <stdlib.h>
#include <string.h>

Adafruit_PWMServoDriver pwm(0x40);

const int LO = 500, HI = 2500;            // electrical limits (as in the calibration firmware)
const int CALIBRATION_STEP = 2;           // us / 20 ms  (ARM)
const int FAST_STEP = 6, FAST_LIMIT = 100;      // ARM FAST (as in the calibration firmware)
const int DIRECT_STEP = 60, DIRECT_LIMIT = 250; // ARM DIRECT (250: margin for the ball unstick mode)
const unsigned long CAL_TIMEOUT = 700;    // ARM / ARM FAST: switch off after 700 ms
const unsigned long HOLD_TIMEOUT = 300;   // ARM DIRECT: return to the centre after 300 ms
const unsigned long OFF_TIMEOUT = 1500;   // ARM DIRECT: switch off after 1.5 s

enum Mode : uint8_t { CAL = 0, FAST = 1, DIRECT = 2 };

int center[2] = {1500, 1500}, current[2] = {1500, 1500}, target[2] = {1500, 1500};
bool ready = false, armed = false, holding = false;
Mode mode = CAL;
float tickUs = 4.88;
unsigned long alive = 0, frame = 0;
char line[48]; uint8_t used = 0; bool overflow = false;

struct Saved { uint16_t magic; int16_t a, b; uint16_t check; };
uint16_t checksum(int a, int b) { return 0xB501 ^ a ^ (b << 1); }
bool valid(int a, int b) { return a >= LO && a <= HI && b >= LO && b <= HI; }

bool off() {
  armed = false; mode = CAL; holding = false; bool ok = true;
  for (uint8_t c = 0; c < 16; c++) if (pwm.setPWM(c, 0, 4096)) ok = false;
  return ok;
}
void fail() { ready = false; off(); Serial.println(F("FAULT I2C: switch off the power supply")); }

void status() {
  Serial.print(F("STATE ")); Serial.print(armed ? 1 : 0);
  for (uint8_t c = 0; c < 2; c++) { Serial.print(' '); Serial.print(current[c]); }
  for (uint8_t c = 0; c < 2; c++) { Serial.print(' '); Serial.print(center[c]); }
  Serial.println();
}
void applied() {
  Serial.print('A'); Serial.print(' '); Serial.print(current[0]);
  Serial.print(' '); Serial.println(current[1]);
}

bool output() {
  Wire.clearWireTimeoutFlag();
  for (uint8_t c = 0; c < 2; c++) {
    if (pwm.setPWM(c, 0, (uint16_t)(current[c] / tickUs + 0.5f)) || Wire.getWireTimeoutFlag()) { fail(); return false; }
  }
  return true;
}

int stepFor() { return mode == DIRECT ? DIRECT_STEP : (mode == FAST ? FAST_STEP : CALIBRATION_STEP); }

// Move current towards target by at most one step. Returns true if anything changed.
bool advance() {
  const int step = stepFor(); bool changed = false;
  for (uint8_t c = 0; c < 2; c++) {
    int d = constrain(target[c] - current[c], -step, step);
    if (d) { current[c] += d; changed = true; }
  }
  return changed;
}

bool readRegister(uint8_t address, uint8_t &value) {
  Wire.beginTransmission(0x40); Wire.write(address);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x40, (uint8_t)1) != (uint8_t)1) return false;
  value = Wire.read(); return !Wire.getWireTimeoutFlag();
}
void diagnostic() {
  uint8_t values[11];
  const uint8_t addresses[11] = {0, 1, 254, 6, 7, 8, 9, 10, 11, 12, 13};
  Wire.clearWireTimeoutFlag();
  for (uint8_t i = 0; i < 11; i++) if (!readRegister(addresses[i], values[i])) { fail(); return; }
  Serial.print(F("DIAG"));
  for (uint8_t i = 0; i < 11; i++) { Serial.print(' '); Serial.print(values[i]); }
  Serial.println();
}

void command() {
  if (!strcmp(line, "STOP")) { if (!off()) fail(); else { Serial.println(F("STOPPED")); status(); } return; }
  if (!ready) { Serial.println(F("FAULT NOT_READY")); return; }
  if (!strcmp(line, "DIAG")) { diagnostic(); return; }
  if (!strcmp(line, "HELLO")) { Serial.println(F("BP05 READY")); Serial.println(F("BPD1 DIRECT")); status(); return; }

  Mode requested = CAL; bool isArm = false;
  if (!strcmp(line, "ARM")) { isArm = true; requested = CAL; }
  else if (!strcmp(line, "ARM FAST")) { isArm = true; requested = FAST; }
  else if (!strcmp(line, "ARM DIRECT")) { isArm = true; requested = DIRECT; }
  if (isArm) {
    if (armed && requested != mode) { Serial.println(F("ERR ALREADY_ARMED")); return; }
    if (!armed) {
      for (uint8_t c = 0; c < 2; c++) current[c] = target[c] = center[c];
      if (!output()) return;
      armed = true; mode = requested; holding = false;
    }
    alive = millis();
    if (mode == FAST) Serial.println(F("MODE FAST 6"));
    if (mode == DIRECT) Serial.println(F("MODE DIRECT"));
    status(); return;
  }
  if (!armed) { Serial.println(F("ERR DISARMED")); return; }
  if (!strcmp(line, "KEEP")) { alive = millis(); return; }
  if (!strcmp(line, "CENTER")) { for (uint8_t c = 0; c < 2; c++) target[c] = center[c]; alive = millis(); return; }
  if (!strcmp(line, "SAVE")) {
    if (mode != CAL) { Serial.println(F("ERR BALANCING_MODE")); return; }
    if (current[0] != target[0] || current[1] != target[1]) { Serial.println(F("ERR MOVING")); return; }
    Saved s = {0xB505, (int16_t)current[0], (int16_t)current[1], checksum(current[0], current[1])};
    EEPROM.put(0, s); center[0] = s.a; center[1] = s.b;
    alive = millis(); Serial.println(F("SAVED")); status(); return;
  }
  if (!strncmp(line, "SET ", 4)) {
    char *p = line + 4, *end; long a = strtol(p, &end, 10);
    if (end == p || *end != ' ') { Serial.println(F("ERR FORMAT")); return; }
    p = end + 1; long b = strtol(p, &end, 10);
    if (end == p || *end || a < LO || a > HI || b < LO || b > HI) { Serial.println(F("ERR RANGE")); return; }
    const int lim = mode == DIRECT ? DIRECT_LIMIT : (mode == FAST ? FAST_LIMIT : 10000);
    if (labs(a - center[0]) > lim || labs(b - center[1]) > lim) { Serial.println(F("ERR BALANCING_RANGE")); return; }
    target[0] = a; target[1] = b; alive = millis(); holding = false;
    if (mode == DIRECT) {
      // Immediate application: saves half a tick (10 ms) on average.
      advance(); frame = millis();
      if (output()) applied();
    }
    return;
  }
  Serial.println(F("ERR COMMAND"));
}

void setup() {
  Serial.begin(115200); Wire.begin(); Wire.setWireTimeout(25000, true);
  if (!pwm.begin() || !off()) { fail(); return; }
  pwm.setPWMFreq(50);
  if (pwm.readPrescale() != 121 || Wire.getWireTimeoutFlag()) { fail(); return; }
  tickUs = 122 * 1000000.0f / pwm.getOscillatorFrequency();
  Saved s; EEPROM.get(0, s);
  if (s.magic == 0xB505 && valid(s.a, s.b) && s.check == checksum(s.a, s.b)) { center[0] = s.a; center[1] = s.b; }
  for (uint8_t c = 0; c < 2; c++) current[c] = target[c] = center[c];
  ready = true; Serial.println(F("BP05 READY")); status();
}

void loop() {
  // Watchdog before reading: late commands do not re-arm the system.
  if (armed) {
    const unsigned long quiet = millis() - alive;
    if (mode == DIRECT) {
      if (quiet > OFF_TIMEOUT) { if (!off()) fail(); else Serial.println(F("STOPPED TIMEOUT")); }
      else if (quiet > HOLD_TIMEOUT && !holding) {
        holding = true; for (uint8_t c = 0; c < 2; c++) target[c] = center[c];
        Serial.println(F("HOLD TIMEOUT"));
      }
    } else if (quiet > CAL_TIMEOUT) { if (!off()) fail(); else Serial.println(F("STOPPED TIMEOUT")); }
  }
  for (uint8_t n = 0; n < 48 && Serial.available(); n++) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!overflow) { line[used] = 0; command(); }
      else { if (!off()) fail(); Serial.println(F("ERR OVERFLOW")); }
      used = 0; overflow = false;
    } else if (used < sizeof(line) - 1) line[used++] = c; else overflow = true;
  }
  if (!armed || millis() - frame < 20) return;
  frame = millis();
  const bool changed = advance();
  if (mode == DIRECT) { if (changed && output()) applied(); }
  else if (output()) status();
}
