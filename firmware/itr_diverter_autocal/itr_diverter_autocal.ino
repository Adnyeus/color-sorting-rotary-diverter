/*
  ITR rotary diverter: colour-sorting demo   (Introduction to Robotics, MTS-417)
  Board : Arduino Uno           Same rig, wiring and controller as the LCS Stage 4 demo.
  Wiring: Encoder A -> D2, Encoder B -> D4, L298N IN3 -> D9, IN4 -> D10, ENB jumper ON, common GND
          TCS34725 colour sensor on the paddle: SDA -> A4, SCL -> A5, VIN -> 5V, GND -> GND
  Colour -> bin:  RED -> A,  YELLOW -> B,  BLACK -> C   (edit COL_BIN below)

  Stand-alone: no MATLAB needed. Everything runs from the Serial Monitor.
  Serial Monitor: 250000 baud, line ending "Newline".

  What it does
    - Inverse kinematics: a pad angle phi becomes a joint command theta* = phi - delta,
      where delta = asin((block/2 + blade/2) / r) is the paddle-face offset (5.65 deg here).
      The sign follows the sweep direction: sweeping towards negative angles, theta* = phi + delta.
    - Trajectory generation: trapezoid (1/3 blend), cubic or quintic, move time T.
    - Tracking control: the LCS PIDF (same structure as the Simulink block) on the moving
      reference, plus optional feedforward from the identified plant
          G_theta(s) = 8.009 / [s(s + 2.4465)]   ->   u_ff = (alpha_ref + 2.4465 omega_ref) / 8.009
    - A sort cycle: home -> theta* -> dwell -> home, with tracking metrics printed after each move.

  New room or new lighting? Run  cal  once (arm at home, motor is switched off during it):
    it picks the sensor gain, learns what EMPTY, RED, YELLOW and BLACK look like here, checks
    that the four are clearly different, and saves the result. Then send  h  and  o  as usual.

  Demo run (automatic colour sorting)
    1. Put the arm on the 0 deg mark by hand. Send  z
    2. Send  h      (motor turns on and the arm holds HOME, 0 deg)
    3. Send  o      (auto mode on)
    4. Put a block in front of the paddle sensor. After 3 matching colour readings (~0.5 s) the
       arm sorts it, returns home and waits. Remove your hand before it starts.
       The next block is accepted only after the sensor has seen the empty pad again.
  Manual: with auto off, put a block in front of the paddle and send  a, b or c
  The whole workcell is on the negative side: the joint never goes above 0 deg.
  Commands are clamped to -90 ... 0 deg, and the sketch aborts outside -95 ... +6.9 deg.
  Send  s  at any time to cut the motor (a bare "s" works even without Newline).

  Commands
    z         zero the angle here (motor off). Do this with the arm on the 0 deg mark.
    e         motor on, hold the current angle
    s         stop: motor off, cancel everything
    h         go home (0 deg)
    a  b  c   sort one block to bin A (-90 deg), B (-50 deg) or C (-30 deg)
    p<deg>    sort one block to a pad at any angle, e.g.  p-40
    m<deg>    move the joint to an angle (no IK), e.g.  m-60
    q<bins>   queue sorts, e.g.  qabcab   (waits PLACE_WAIT_S at home for the next block)
    1 2 3     profile: 1 trapezoid, 2 cubic, 3 quintic
    t<sec>    move time, 0.2 to 3.0 s, e.g.  t0.8
    f         feedforward on/off
    v<volts>  Coulomb-friction feedforward voltage, e.g.  v0.6   (0 = off)
    o         auto colour sorting on/off
    cal       automatic colour calibration (about 30 s, stored in EEPROM, survives power-off)
    calclear  forget the calibration and go back to the default thresholds
    k         read the colour sensor once (R G B C, G/R, B/R and the detected colour)
    r         stream colour readings every 160 ms while idle, on/off (for re-calibration)
    l         CSV logging on/off      ?  status
  Log lines (during motion): t_ms,ref_rad,theta_rad,u_V,ff_V   Lines starting with # are messages.
*/

#include <Wire.h>
#include <EEPROM.h>

// ---------------- controller (LCS Stage 4 gains) ----------------
const float Kp = 15.08, Ki = 25.00, Kd = 2.05, Tf = 0.030;
const float VSAT  = 12.0;      // saturation used in Simulink
const float VFULL = 13.7;      // motor-terminal voltage at PWM 255 (re-measure if the supply changes)

// ---------------- identified plant, used only for feedforward ----------------
// theta'' = -PLANT_A * theta' + PLANT_K * u      (arm + 2 x 80 g masses; the paddle adds about 9 % inertia)
const float PLANT_K = 8.009, PLANT_A = 2.4465;
float VC = 0.0;   // Coulomb-friction voltage. From plant_identified.mat: VC = P.Tc / P.K1. 0 = off.

// ---------------- workcell geometry (angles from the 0 deg mark, lengths in mm) ----------------
// All on the negative side of the 0 deg mark. The arm sweeps from HOME (0) towards -90 and back.
// Pads are 34 mm (about 15 deg at r = 127), so keep bins >= 20 deg apart.
const float HOME_DEG = 0.0;
const float INFEED_DEG = 0.0;                    // block is placed in front of the paddle sensor at HOME
const float BIN_DEG[3] = {-90.0, -50.0, -30.0};   // A, B, C pad centres
const float R_PAD = 127.0, BLOCK = 22.0, BLADE_T = 3.0;
const float SOFT_MIN_DEG = -90.0, SOFT_MAX_DEG = 0.0;   // workspace 0 to -90 deg: commands clamped here
const float DWELL_S = 0.30;                      // pause at the bin before returning
const float PLACE_WAIT_S = 3.0;                  // queue mode: time to place the next block
const float SLIP_MU = 0.3;                       // only for the slip warning (block on plate)

// ---------------- defaults (change from the Serial Monitor) ----------------
uint8_t profile = 2;           // 0 trapezoid, 1 cubic, 2 quintic
float moveT = 0.8;             // s
bool useFF = true;
bool logOn = true;

// ---------------- direction ----------------
// Same encoder/motor sign as the LCS demo. Every sweep runs from HOME (0) towards negative angles.
const int8_t DIR = -1;

// ---------------- safety ----------------
const float TH_MIN = -1.66, TH_MAX = 0.12;  // rad: abort below -95 deg or above +6.9 deg (no hard stops)
const float SAT_TIMEOUT_S = 2.0;             // abort if saturated this long (stalled on a stop)

// ---------------- hardware ----------------
const uint8_t ENC_A = 2, ENC_B = 4, IN3 = 9, IN4 = 10;
const unsigned long TS_US = 2000;
const float TS = TS_US * 1e-6;
const float CPR = 896.2;                      // counts per output rev, 4x decoding
const uint8_t LOG_EVERY = 5;                  // log every 5 samples = 10 ms
const float D2R = PI / 180.0;
const float HOME = HOME_DEG * D2R;

// ---------------- encoder (unchanged from the LCS demo) ----------------
volatile long cnt = 0;
volatile uint8_t lastAB = 0;
const int8_t QTAB[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
inline void decode() {
  uint8_t ab = (((PIND >> 2) & 1) << 1) | ((PIND >> 4) & 1);
  cnt -= QTAB[(lastAB << 2) | ab];
  lastAB = ab;
}
void isrA() { decode(); }
ISR(PCINT2_vect) { decode(); }
long readCount() { noInterrupts(); long c = cnt; interrupts(); return c; }
void zeroCount() { noInterrupts(); cnt = 0; interrupts(); }
float readAngle() { return DIR * readCount() * (2.0 * PI / CPR); }

void setVolts(float u) {
  int p = (int)lroundf(DIR * u / VFULL * 255.0);
  p = constrain(p, -255, 255);
  if (p > 0)      { digitalWrite(IN4, LOW); analogWrite(IN3, p); }
  else if (p < 0) { digitalWrite(IN3, LOW); analogWrite(IN4, -p); }
  else            { digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); }
}


// =====================================================================================
// TCS34725 colour sensor (settings and thresholds carried over from the calibration sketch)
// =====================================================================================
#define TCS34725_ADDR 0x29
#define ENABLE_REG  0x00
#define ATIME_REG   0x01
#define CONTROL_REG 0x0F
#define ID_REG      0x12
#define CDATA_REG   0x14
#define ENABLE_PON  0x01
#define ENABLE_AEN  0x02
#define GAIN_1X     0x00
#define GAIN_4X     0x01
#define GAIN_16X    0x02
#define GAIN_60X    0x03

#define ATIME_VALUE  0xC0     // 154 ms
#define GAIN_VALUE   GAIN_1X  // 1x gain (default; calibration may pick another)
uint8_t sensorGain = GAIN_VALUE;
const char* const GAIN_NAME[4] = {"1x", "4x", "16x", "60x"};

// ---- calibrated thresholds (unchanged) ----
const uint16_t NO_OBJECT_C_MIN    = 20;   // total darkness
const uint16_t BLACK_R_THRESHOLD  = 58;   // black max R ~48; red starts ~70
// Empty air has G/R ~1.45 and B/R ~1.30; black object has G/R ~1.00 and B/R ~0.90
const float EMPTY_GR_MIN = 1.25;
const float EMPTY_BR_MIN = 1.15;
// Red G/R ~0.28-0.32, yellow G/R ~0.63-0.64
const float YELLOW_GR_MIN = 0.48;
const float YELLOW_BR_MAX = 0.40;

// ---- colour codes (numbers instead of String, so the heap stays clean during long demos) ----
const uint8_t COL_NONE = 0, COL_BLACK = 1, COL_YELLOW = 2, COL_RED = 3, COL_UNKNOWN = 4, COL_SAT = 5;
const char* const COL_NAME[6] = {"NO OBJECT", "BLACK", "YELLOW", "RED", "UNKNOWN", "SATURATED"};
const int8_t COL_BIN[6] = {-1, 2, 1, 0, -1, -1};   // bin index for each colour: RED->A(0), YELLOW->B(1), BLACK->C(2)

// ---- auto-sort settings ----
const uint16_t SENSE_MS = 160;      // one reading per integration period (154 ms)
const uint8_t  STABLE_N = 3;        // matching readings in a row before sorting (~0.5 s)

void write8(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TCS34725_ADDR);
  Wire.write(0x80 | reg);
  Wire.write(val);
  Wire.endTransmission();
}
uint8_t read8(uint8_t reg) {
  Wire.beginTransmission(TCS34725_ADDR);
  Wire.write(0x80 | reg);
  Wire.endTransmission();
  Wire.requestFrom(TCS34725_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}
uint16_t read16(uint8_t reg) {
  Wire.beginTransmission(TCS34725_ADDR);
  Wire.write(0x80 | reg);
  Wire.endTransmission();
  Wire.requestFrom(TCS34725_ADDR, (uint8_t)2);
  uint16_t low = Wire.read();
  uint16_t high = Wire.read();
  return (high << 8) | low;
}
void initSensor() {
  write8(ENABLE_REG, ENABLE_PON);
  delay(3);
  write8(ENABLE_REG, ENABLE_PON | ENABLE_AEN);
  write8(ATIME_REG, ATIME_VALUE);
  write8(CONTROL_REG, sensorGain);
  delay(10);
}
void getRGB(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c) {
  c = read16(CDATA_REG);
  r = read16(CDATA_REG + 2);
  g = read16(CDATA_REG + 4);
  b = read16(CDATA_REG + 6);
}

// =====================================================================================
// Automatic colour calibration
//   Each reading becomes a feature vector: ln(G/R) and ln(B/R), the same colour ratios the
//   hand-tuned thresholds used (they do not change when the light gets brighter or dimmer),
//   plus a weighted log of the brightness, which helps separate BLACK from the others. Calibration stores the mean vector of each class
//   (EMPTY, BLACK, YELLOW, RED) and how much it scattered. A reading is given the nearest class,
//   or UNKNOWN if it is far from all of them.
// =====================================================================================
const uint8_t NCLS = 4;                       // index = colour code: 0 NONE, 1 BLACK, 2 YELLOW, 3 RED
const float   W_BRIGHT = 0.30;                // weight of log10(brightness) against the colour ratios
const float   THR_MIN  = 0.08;                // smallest acceptance radius
const float   THR_K    = 4.0;                 // acceptance radius = THR_K x scatter of the class
const uint8_t CAL_N    = 12;                  // readings per class (~2 s)
const uint16_t CAL_MAGIC = 0xC0A5;
const uint16_t CAL_C_LO = 3000, CAL_C_HI = 30000;   // target clear count for the lightest block

struct ColourCal {
  uint16_t magic;
  uint8_t gain;
  float mu[NCLS][4];
  float thr[NCLS];
  uint16_t check;
};
ColourCal cal;
bool calOK = false;

uint16_t calChecksum() {
  uint16_t sum = 0; const uint8_t *p = (const uint8_t *)&cal;
  for (uint16_t i = 0; i < sizeof(ColourCal) - sizeof(uint16_t); i++) sum = sum * 31 + p[i];
  return sum;
}
void loadCal() {
  EEPROM.get(0, cal);
  calOK = (cal.magic == CAL_MAGIC && cal.gain <= GAIN_60X && cal.check == calChecksum());
  if (calOK) { sensorGain = cal.gain; write8(CONTROL_REG, sensorGain); }
}
void saveCal() { cal.magic = CAL_MAGIC; cal.check = calChecksum(); EEPROM.put(0, cal); }

void features(uint16_t r, uint16_t g, uint16_t b, uint16_t c, float f[4]) {
  f[0] = log(((float)g + 1.0) / ((float)r + 1.0));
  f[1] = log(((float)b + 1.0) / ((float)r + 1.0));
  f[2] = W_BRIGHT * log10((float)c + 1.0);
  f[3] = 0;
}
float fdist(const float a[4], const float b[4]) {
  float d = 0; for (uint8_t i = 0; i < 4; i++) { float x = a[i] - b[i]; d += x * x; }
  return sqrt(d);
}
// nearest class and its distance
uint8_t nearestClass(const float f[4], float &dBest) {
  uint8_t k = 0; dBest = 1e9;
  for (uint8_t i = 0; i < NCLS; i++) { float d = fdist(f, cal.mu[i]); if (d < dBest) { dBest = d; k = i; } }
  return k;
}
// calibrated: nearest class; not calibrated: the team's fixed thresholds
uint8_t detectColor(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
  if (c >= 65000) return COL_SAT;
  if (calOK) {
    float f[4], d; features(r, g, b, c, f);
    uint8_t k = nearestClass(f, d);
    return (d <= cal.thr[k]) ? k : COL_UNKNOWN;
  }
  if (c < NO_OBJECT_C_MIN) return COL_NONE;
  if (r == 0) return COL_BLACK;
  float gr = (float)g / (float)r;
  float br = (float)b / (float)r;
  if (r < BLACK_R_THRESHOLD && gr > EMPTY_GR_MIN && br > EMPTY_BR_MIN) return COL_NONE;   // ambient, empty pad
  if (r < BLACK_R_THRESHOLD) return COL_BLACK;
  if (gr > YELLOW_GR_MIN && br < YELLOW_BR_MAX) return COL_YELLOW;
  if (gr < YELLOW_GR_MIN) return COL_RED;
  return COL_UNKNOWN;
}
void printReading(uint8_t col, uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
  Serial.print(F("# Color: ")); Serial.print(COL_NAME[col]);
  Serial.print(F(" | R:")); Serial.print(r); Serial.print(F(" G:")); Serial.print(g);
  Serial.print(F(" B:")); Serial.print(b); Serial.print(F(" C:")); Serial.print(c);
  if (r > 0) {
    Serial.print(F("  G/R:")); Serial.print((float)g / (float)r, 2);
    Serial.print(F(" B/R:")); Serial.print((float)b / (float)r, 2);
  }
  if (calOK) {                                   // distance to each learned class (smaller = closer)
    float f[4]; features(r, g, b, c, f);
    Serial.print(F("  dist E/K/Y/R:"));
    for (uint8_t i = 0; i < NCLS; i++) { Serial.print(' '); Serial.print(fdist(f, cal.mu[i]), 3); }
  }
  Serial.println();
}

void stopAll();                                   // defined further down (sequencer section)
// ---- blocking helpers used only by the calibration routine (motor is off while it runs) ----
// returns false if the user sent s (abort)
bool waitEnter() {
  while (Serial.available()) Serial.read();
  while (true) {
    if (Serial.available()) {
      char ch = Serial.read();
      if (ch == 's' || ch == 'S') return false;
      if (ch == '\n') return true;
    }
  }
}
void settle() { delay(2 * SENSE_MS); }            // let a fresh integration finish after a change
void readRaw(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c) { delay(SENSE_MS); getRGB(r, g, b, c); }

// average CAL_N readings of the current class; returns false if anything saturates
bool captureClass(uint8_t k) {
  float fs[CAL_N][4];
  for (uint8_t j = 0; j < 4; j++) cal.mu[k][j] = 0;
  for (uint8_t n = 0; n < CAL_N; n++) {
    uint16_t r, g, b, c; readRaw(r, g, b, c);
    if (c >= 65000) { Serial.println(F("# saturated: too much light on the sensor")); return false; }
    features(r, g, b, c, fs[n]);
    for (uint8_t j = 0; j < 4; j++) cal.mu[k][j] += fs[n][j] / CAL_N;
  }
  float spread = 0;                               // RMS distance of the readings from their mean
  for (uint8_t n = 0; n < CAL_N; n++) { float d = fdist(fs[n], cal.mu[k]); spread += d * d / CAL_N; }
  spread = sqrt(spread);
  cal.thr[k] = max(THR_MIN, THR_K * spread);
  Serial.print(F("# ")); Serial.print(COL_NAME[k]); Serial.print(F(" learned, scatter "));
  Serial.print(spread, 4); Serial.print(F(", accept radius ")); Serial.println(cal.thr[k], 3);
  return true;
}

void runCalibration() {
  stopAll();
  Serial.println(F("# ===== COLOUR CALIBRATION =====  (motor off; send s to abort)"));
  Serial.println(F("# Keep the arm at home and the lighting as it will be during the demo."));
  const uint8_t ORDER[NCLS] = {COL_YELLOW, COL_RED, COL_BLACK, COL_NONE};   // lightest block first: sets the gain
  for (uint8_t step = 0; step < NCLS; step++) {
    uint8_t k = ORDER[step];
    Serial.print(F("# Step ")); Serial.print(step + 1); Serial.print(F("/4: "));
    if (k == COL_NONE) Serial.println(F("REMOVE the block (empty position), then press Enter"));
    else { Serial.print(F("place the ")); Serial.print(COL_NAME[k]); Serial.println(F(" block in front of the paddle, then press Enter")); }
    if (!waitEnter()) { Serial.println(F("# calibration aborted, previous settings kept")); loadCal(); return; }

    if (step == 0) {                              // automatic gain on the lightest block
      for (uint8_t it = 0; it < 6; it++) {
        write8(CONTROL_REG, sensorGain); settle();
        uint16_t r, g, b, c; readRaw(r, g, b, c);
        Serial.print(F("# gain ")); Serial.print(GAIN_NAME[sensorGain]); Serial.print(F(": C = ")); Serial.println(c);
        if (c > CAL_C_HI && sensorGain > GAIN_1X) sensorGain--;
        else if (c < CAL_C_LO && sensorGain < GAIN_60X) sensorGain++;
        else break;
      }
      cal.gain = sensorGain;
      Serial.print(F("# using gain ")); Serial.println(GAIN_NAME[sensorGain]);
    }
    if (!captureClass(k)) { Serial.println(F("# calibration failed (shade the sensor or move the light), previous settings kept")); loadCal(); return; }
  }
  // check that every pair of classes is clearly separated
  bool good = true;
  for (uint8_t i = 0; i < NCLS; i++) for (uint8_t j = i + 1; j < NCLS; j++) {
    float d = fdist(cal.mu[i], cal.mu[j]);
    if (d < cal.thr[i] + cal.thr[j]) {
      good = false;
      Serial.print(F("# WARNING: ")); Serial.print(COL_NAME[i]); Serial.print(F(" and ")); Serial.print(COL_NAME[j]);
      Serial.print(F(" look too similar (distance ")); Serial.print(d, 3); Serial.println(F(")"));
      // shrink both radii so they no longer overlap; readings in between become UNKNOWN
      float k2 = 0.45 * d / max(cal.thr[i], cal.thr[j]);
      if (k2 < 1) { cal.thr[i] *= k2; cal.thr[j] *= k2; }
    }
  }
  saveCal(); calOK = true;
  Serial.println(good ? F("# calibration OK and saved. Send h, then o.")
                      : F("# calibration saved, but check the warning above: try again with steadier light"));
}

// ---------------- trajectory shapes s(u), s'(u), s''(u) on u = t/T in [0,1] ----------------
const char* const PROF_NAME[3] = {"trapezoid", "cubic", "quintic"};
const float PEAK_V[3] = {1.5, 1.5, 1.875};     // peak s'  -> peak omega = PEAK_V * dTh / T
const float PEAK_A[3] = {4.5, 6.0, 5.7735};    // peak |s''| -> peak alpha = PEAK_A * dTh / T^2
void shape(uint8_t k, float u, float &s, float &sd, float &sdd) {
  if (u <= 0) { s = 0; sd = 0; sdd = 0; return; }
  if (u >= 1) { s = 1; sd = 0; sdd = 0; return; }
  if (k == 0) {                                   // trapezoidal velocity, 1/3 blends
    if (u < 1.0 / 3)      { s = 2.25 * u * u;              sd = 4.5 * u; sdd = 4.5; }
    else if (u < 2.0 / 3) { s = 0.25 + 1.5 * (u - 1.0 / 3); sd = 1.5;     sdd = 0;   }
    else { float w = 1 - u; s = 1 - 2.25 * w * w;           sd = 4.5 * w; sdd = -4.5; }
  } else if (k == 1) {                            // cubic
    s = u * u * (3 - 2 * u); sd = 6 * u * (1 - u); sdd = 6 - 12 * u;
  } else {                                        // quintic
    float u3 = u * u * u;
    s = u3 * (10 + u * (-15 + 6 * u));
    sd = 30 * u * u * (1 - u) * (1 - u);
    sdd = 60 * u * (1 - u) * (1 - 2 * u);
  }
}

// ---------------- sequencer ----------------
// plain constants, not an enum: the Arduino IDE writes function prototypes at the top of the
// sketch, before an enum would be declared, which breaks any function taking it as a parameter
const uint8_t ST_MOVE = 0, ST_DWELL = 1;
struct Step { uint8_t type; float val; };       // MOVE: target (rad), DWELL: seconds
Step steps[6];
uint8_t nSteps = 0, iStep = 0;
bool running = false, segActive = false;
float segTh0 = 0, segTh1 = 0, segT = 1, segTime = 0;

char qbuf[24];                                   // queued bins, e.g. "abcab"
uint8_t qPos = 0, qEnd = 0;
float waitLeft = -1;                             // >= 0: counting down to the next queued sort

// ---------------- controller state ----------------
bool enabled = false;
float thRef = 0, wRef = 0, aRef = 0;
float I = 0, Dterm = 0, ePrev = 0, lastE = 0, satTime = 0;
float mMaxE = 0, mPeakU = 0;                     // per-move metrics
unsigned long seqTicks = 0;

void stopAll() {
  setVolts(0);
  enabled = running = segActive = false;
  qPos = qEnd = 0; waitLeft = -1;
  wRef = aRef = 0;
}
void fault(const __FlashStringHelper *msg) {
  stopAll();
  Serial.print(F("# ABORT: ")); Serial.println(msg);
}
void ensureEnabled() {
  if (enabled) return;
  thRef = readAngle(); wRef = aRef = 0;
  I = 0; Dterm = 0; ePrev = 0; satTime = 0;
  enabled = true;
  Serial.print(F("# motor on, holding ")); Serial.print(thRef / D2R, 1); Serial.println(F(" deg"));
}
void startSequence() {
  running = true; iStep = 0; segActive = false; seqTicks = 0;
  if (logOn) Serial.println(F("# t_ms,ref_rad,theta_rad,u_V,ff_V"));
}
void addStep(uint8_t t, float v) { if (nSteps < 6) { steps[nSteps].type = t; steps[nSteps].val = v; nSteps++; } }
float clampCmd(float rad) { return constrain(rad, SOFT_MIN_DEG * D2R, SOFT_MAX_DEG * D2R); }

bool sortTo(float padDeg) {
  if (running) { Serial.println(F("# busy")); return false; }
  ensureEnabled();
  if (fabs(thRef - HOME) > 0.005) {
    Serial.println(F("# not at home: send h, put the block in front of the paddle, then sort"));
    qPos = qEnd = 0;
    return false;
  }
  // inverse kinematics with the paddle-face offset
  float phi = padDeg * D2R;
  float delta = asin((BLOCK * 0.5 + BLADE_T * 0.5) / R_PAD);
  // the block sits ahead of the paddle face in the direction of the sweep, so the paddle stops
  // delta short of the pad angle: sweeping towards negative angles, theta* = phi + delta
  float sweepDir = (phi >= HOME) ? 1.0 : -1.0;
  float cmd = clampCmd(phi - sweepDir * delta);
  Serial.print(F("# IK: pad ")); Serial.print(padDeg, 1);
  Serial.print(F(" deg  (x,y) = (")); Serial.print(R_PAD * cos(phi), 1); Serial.print(',');
  Serial.print(R_PAD * sin(phi), 1); Serial.print(F(") mm  delta ")); Serial.print(delta / D2R, 2);
  Serial.print(F(" deg  ->  joint ")); Serial.print(cmd / D2R, 2); Serial.println(F(" deg"));
  nSteps = 0;
  addStep(ST_MOVE, cmd);
  addStep(ST_DWELL, DWELL_S);
  addStep(ST_MOVE, HOME);
  startSequence();
  return true;
}
void startNextQueued() {
  waitLeft = -1;
  while (qPos < qEnd) {
    char c = qbuf[qPos++];
    if (c >= 'a' && c <= 'c') {
      Serial.print(F("# queue: bin ")); Serial.println((char)(c - 32));
      sortTo(BIN_DEG[c - 'a']);
      return;
    }
  }
}
void moveTo(float rad) {
  if (running) { Serial.println(F("# busy")); return; }
  ensureEnabled();
  nSteps = 0; addStep(ST_MOVE, clampCmd(rad)); startSequence();
}

// one sequencer step per control tick
void advance() {
  if (!segActive) {
    if (iStep >= nSteps) {
      running = false; wRef = aRef = 0;
      Serial.println(F("# done"));
      if (qPos < qEnd) {
        waitLeft = PLACE_WAIT_S;
        Serial.print(F("# place the next block in front of the paddle: next sweep in "));
        Serial.print(PLACE_WAIT_S, 1); Serial.println(F(" s"));
      }
      return;
    }
    segActive = true; segTime = 0;
    if (steps[iStep].type == ST_MOVE) {
      segTh0 = thRef; segTh1 = steps[iStep].val; segT = moveT;
      mMaxE = 0; mPeakU = 0;
      float d = fabs(segTh1 - segTh0);
      Serial.print(F("# move ")); Serial.print(segTh0 / D2R, 1); Serial.print(F(" -> "));
      Serial.print(segTh1 / D2R, 1); Serial.print(F(" deg  ")); Serial.print(PROF_NAME[profile]);
      Serial.print(F(" T=")); Serial.print(segT, 2);
      Serial.print(F(" s  peak w ")); Serial.print(PEAK_V[profile] * d / segT, 2);
      float aPk = PEAK_A[profile] * d / (segT * segT);
      Serial.print(F(" rad/s  peak a ")); Serial.print(aPk, 1); Serial.print(F(" rad/s^2"));
      float aSlip = SLIP_MU * 9.81 / (R_PAD * 1e-3);
      if (fabs(segTh1 - HOME) > fabs(segTh0 - HOME) && aPk > aSlip) { Serial.print(F("  WARNING > slip limit ")); Serial.print(aSlip, 1); }
      Serial.println();
    }
  }
  segTime += TS;
  if (steps[iStep].type == ST_MOVE) {
    float dTh = segTh1 - segTh0, s, sd, sdd;
    shape(profile, segTime / segT, s, sd, sdd);
    thRef = segTh0 + dTh * s;
    wRef = dTh * sd / segT;
    aRef = dTh * sdd / (segT * segT);
    if (segTime >= segT) {
      thRef = segTh1; wRef = aRef = 0;
      Serial.print(F("# end of move: max|e| ")); Serial.print(mMaxE, 4);
      Serial.print(F(" rad  e(T) ")); Serial.print(lastE, 4);
      Serial.print(F(" rad  peak|u| ")); Serial.print(mPeakU, 1); Serial.println(F(" V"));
      segActive = false; iStep++;
    }
  } else {
    wRef = aRef = 0;
    if (segTime >= steps[iStep].val) {
      Serial.print(F("# after dwell: e ")); Serial.print(lastE, 4);
      Serial.print(F(" rad (")); Serial.print(lastE * R_PAD, 1); Serial.println(F(" mm at the pad)"));
      segActive = false; iStep++;
    }
  }
}

// ---------------- 2 ms control tick ----------------
void tick() {
  float th = readAngle();
  if (!running && waitLeft >= 0) { waitLeft -= TS; if (waitLeft < 0) startNextQueued(); }
  if (running) advance();
  if (!enabled) { setVolts(0); return; }

  float e = thRef - th;
  Dterm = (Tf * Dterm + Kd * (e - ePrev)) / (Tf + TS);      // PIDF, backward Euler, filter on error
  ePrev = e;
  float ff = 0;
  if (useFF) {
    ff = (aRef + PLANT_A * wRef) / PLANT_K;
    if (wRef > 0.02) ff += VC; else if (wRef < -0.02) ff -= VC;
  }
  float v = ff + Kp * e + I + Dterm;
  float u = constrain(v, -VSAT, VSAT);
  bool sat = (v != u);
  if (!(sat && (v * e > 0))) I += Ki * e * TS;              // clamping anti-windup
  setVolts(u);
  lastE = e;

  satTime = sat ? satTime + TS : 0;
  if (th < TH_MIN || th > TH_MAX) { fault(F("angle outside safe range")); return; }
  if (satTime > SAT_TIMEOUT_S)    { fault(F("saturated too long (stalled on a stop?)")); return; }

  if (running && segActive && steps[iStep].type == ST_MOVE) {
    if (fabs(e) > mMaxE) mMaxE = fabs(e);
    if (fabs(u) > mPeakU) mPeakU = fabs(u);
  }
  if (running && logOn && (seqTicks % LOG_EVERY == 0)) {
    Serial.print((unsigned long)(seqTicks * TS * 1000.0 + 0.5)); Serial.print(',');
    Serial.print(thRef, 4); Serial.print(','); Serial.print(th, 4); Serial.print(',');
    Serial.print(u, 3); Serial.print(','); Serial.println(ff, 3);
  }
  if (running) seqTicks++;
}

// ---------------- automatic colour sorting ----------------
bool autoMode = false, armed = true, streamOn = false;
uint8_t lastCol = COL_NONE, stableN = 0;
unsigned long lastSense = 0;

// Runs from loop() only while the arm is not moving, so the I2C reads never disturb a sweep.
void senseStep() {
  if (running) return;
  if (!autoMode && !streamOn) return;
  if (millis() - lastSense < SENSE_MS) return;
  lastSense = millis();
  uint16_t r, g, b, c;
  getRGB(r, g, b, c);
  uint8_t col = detectColor(r, g, b, c);
  if (streamOn) printReading(col, r, g, b, c);
  if (!autoMode) return;

  if (col == COL_NONE) {                          // empty pad: ready for the next block
    if (!armed) Serial.println(F("# infeed clear: ready for the next block"));
    armed = true; stableN = 0; lastCol = col;
    return;
  }
  if (col == lastCol) { if (stableN < 255) stableN++; } else { stableN = 1; lastCol = col; }
  if (!armed || stableN < STABLE_N) return;
  if (!enabled || fabs(thRef - HOME) > 0.005 || waitLeft >= 0) return;   // only sort from home

  int8_t bin = COL_BIN[col];
  armed = false; stableN = 0;
  if (bin < 0) {
    Serial.print(F("# colour ")); Serial.print(COL_NAME[col]);
    Serial.println(F(": no bin for it. Remove the block."));
    printReading(col, r, g, b, c);
    return;
  }
  Serial.print(F("# detected ")); Serial.print(COL_NAME[col]);
  Serial.print(F(" -> bin ")); Serial.println((char)('A' + bin));
  sortTo(BIN_DEG[bin]);
}

// ---------------- serial commands ----------------
void printStatus() {
  Serial.print(F("# motor ")); Serial.print(enabled ? F("on") : F("off"));
  Serial.print(F("  angle ")); Serial.print(readAngle() / D2R, 2);
  Serial.print(F(" deg  ref ")); Serial.print(thRef / D2R, 2);
  Serial.print(F(" deg  profile ")); Serial.print(PROF_NAME[profile]);
  Serial.print(F("  T ")); Serial.print(moveT, 2);
  Serial.print(F(" s  FF ")); Serial.print(useFF ? F("on") : F("off"));
  Serial.print(F("  VC ")); Serial.print(VC, 2);
  Serial.print(F(" V  log ")); Serial.print(logOn ? F("on") : F("off"));
  Serial.print(F("  auto ")); Serial.println(autoMode ? F("on") : F("off"));
  Serial.print(F("# colour: ")); Serial.print(calOK ? F("calibrated") : F("default thresholds"));
  Serial.print(F(", gain ")); Serial.println(GAIN_NAME[sensorGain]);
}
void printHelp() {
  Serial.println(F("# z zero | e hold | s stop | h home | a b c sort | p<deg> sort to pad | m<deg> move"));
  Serial.println(F("# q<bins> queue | 1 2 3 profile | t<sec> time | f FF | v<V> friction FF | l log | ? status"));
  Serial.println(F("# o auto colour sort | k read colour once | r stream colour readings"));
  Serial.println(F("# cal calibrate colours | calclear forget calibration"));
  Serial.println(F("# colours: RED -> A, YELLOW -> B, BLACK -> C"));
}
void handle(char *s) {
  while (*s == ' ') s++;
  char c = tolower(*s);
  float arg = atof(s + 1);
  if (tolower(s[0]) == 'c' && tolower(s[1]) == 'a' && tolower(s[2]) == 'l') {    // "cal" / "calclear"
    if (running) { Serial.println(F("# busy (s to stop)")); return; }
    autoMode = false;
    if (tolower(s[3]) == 'c') {
      EEPROM.put(0, (uint16_t)0); calOK = false; sensorGain = GAIN_VALUE; write8(CONTROL_REG, sensorGain);
      Serial.println(F("# calibration cleared: default thresholds, gain 1x"));
    } else runCalibration();
    return;
  }
  if (running && c != 's' && c != '?' && c != 'o') { Serial.println(F("# busy (s to stop)")); return; }
  switch (c) {
    case 's': stopAll(); Serial.println(F("# stopped, motor off")); break;
    case 'z': stopAll(); zeroCount(); thRef = 0; Serial.println(F("# angle zeroed here, motor off. Send h to hold HOME (0 deg)")); break;
    case 'e': ensureEnabled(); break;
    case 'h': moveTo(HOME); break;
    case 'a': case 'b': case 'c': qPos = qEnd = 0; sortTo(BIN_DEG[c - 'a']); break;
    case 'p': qPos = qEnd = 0; sortTo(arg); break;
    case 'm': moveTo(arg * D2R); break;
    case 'q': {
      if (autoMode) { autoMode = false; Serial.println(F("# auto mode off (queue takes over)")); }
      qPos = qEnd = 0;
      for (char *p = s + 1; *p && qEnd < sizeof(qbuf); p++) {
        char b = tolower(*p);
        if (b >= 'a' && b <= 'c') qbuf[qEnd++] = b;
      }
      Serial.print(F("# queued ")); Serial.print(qEnd); Serial.println(F(" sorts"));
      startNextQueued();
      break;
    }
    case '1': case '2': case '3': profile = c - '1';
      Serial.print(F("# profile ")); Serial.println(PROF_NAME[profile]); break;
    case 't': if (arg >= 0.2 && arg <= 3.0) moveT = arg;
      Serial.print(F("# T = ")); Serial.print(moveT, 2); Serial.println(F(" s")); break;
    case 'f': useFF = !useFF; Serial.print(F("# feedforward ")); Serial.println(useFF ? F("on") : F("off")); break;
    case 'v': VC = constrain(arg, 0.0, 3.0); Serial.print(F("# VC = ")); Serial.print(VC, 2); Serial.println(F(" V")); break;
    case 'l': logOn = !logOn; Serial.print(F("# log ")); Serial.println(logOn ? F("on") : F("off")); break;
    case 'o':
      autoMode = !autoMode; armed = false; stableN = 0; lastCol = COL_NONE;
      qPos = qEnd = 0; waitLeft = -1;
      Serial.print(F("# auto colour sorting ")); Serial.println(autoMode ? F("ON") : F("off"));
      if (autoMode) {
        if (!enabled || fabs(thRef - HOME) > 0.005) Serial.println(F("# arm is not home yet: send h"));
        Serial.println(F("# waiting to see the empty position, then place a block in front of the paddle"));
      }
      break;
    case 'k': { uint16_t r, g, b, cc; getRGB(r, g, b, cc); printReading(detectColor(r, g, b, cc), r, g, b, cc); break; }
    case 'r': streamOn = !streamOn; Serial.print(F("# colour stream ")); Serial.println(streamOn ? F("on") : F("off")); break;
    case '?': printStatus(); break;
    default: printHelp();
  }
}
char lineBuf[32];
uint8_t lineLen = 0;
void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (lineLen == 0 && (ch == 's' || ch == 'S')) {          // instant stop, no Enter needed
      stopAll(); Serial.println(F("# stopped, motor off")); continue;
    }
    if (ch == '\n') { lineBuf[lineLen] = 0; if (lineLen) handle(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = ch;
  }
}

// ---------------- setup / loop ----------------
unsigned long nextT;
void setup() {
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  TCCR1B = (TCCR1B & 0xF8) | 0x02;               // 3.92 kHz PWM, same as during identification
  pinMode(ENC_A, INPUT_PULLUP); pinMode(ENC_B, INPUT_PULLUP);
  lastAB = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrA, CHANGE);
  PCICR |= (1 << PCIE2); PCMSK2 |= (1 << PCINT20);
  Serial.begin(250000);
  Wire.begin();
  Wire.setClock(400000);                          // short I2C reads, so the 2 ms loop barely notices
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);                // a loose sensor wire cannot freeze the motor loop
#endif
  initSensor();
  uint8_t id = read8(ID_REG);
  if (id == 0x44 || id == 0x4D) {
    Serial.println(F("# TCS34725 found"));
    loadCal();
    if (calOK) { Serial.print(F("# colour calibration loaded (gain ")); Serial.print(GAIN_NAME[sensorGain]); Serial.println(F(")")); }
    else Serial.println(F("# no colour calibration stored: using default thresholds. Send cal to calibrate."));
  }
  else { Serial.print(F("# WARNING: colour sensor not found (ID 0x")); Serial.print(id, HEX); Serial.println(F("). Check SDA A4 / SCL A5.")); }
  Serial.println(F("# READY  ITR diverter. Arm on the 0 deg mark, then send z, h, o."));
  printHelp();
  nextT = micros();
}
void loop() {
  pollSerial();
  senseStep();
  if ((long)(micros() - nextT) >= 0) {
    nextT += TS_US;
    if ((long)(micros() - nextT) > 20000L) nextT = micros() + TS_US;   // fell far behind: resync
    tick();
  }
}