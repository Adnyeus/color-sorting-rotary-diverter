/*
  TCS34725_Calibrate.ino  -  colour-sensor calibration for the ITR rotary diverter

  What it does
    Takes 30 readings each of the empty pad, the red, yellow and black blocks,
    works out the five thresholds the sorting firmware uses, prints them ready to
    paste, and lets you test them live before you paste.

  Wiring (same as the diverter):  SDA -> A4, SCL -> A5, VIN -> 5V, GND -> GND
  Serial Monitor: 115200 baud, line ending "Newline"

  Do the calibration ON THE RIG, with the paddle at home (0 deg) and the sensor at its
  normal height, under the lighting you will demo in. The sensor settings below
  (154 ms, 1x gain) are the same as the firmware's, so the thresholds carry over.

  Commands
    e   capture the EMPTY pad (no block)
    r   capture the RED block       (hold it where the paddle meets it)
    y   capture the YELLOW block
    k   capture the BLACK block
    c   compute thresholds and print the lines to paste
    t   test: live classification with the new thresholds (send any key to stop)
    s   show the statistics captured so far
    x   clear everything and start again
    ?   help

  During each capture, move the block a few millimetres around its normal position
  and tilt it slightly, so the thresholds cover how it really sits on the pad.
*/

#include <Wire.h>

// ---------------- sensor registers and settings (identical to the firmware) ----------------
#define TCS34725_ADDR 0x29
#define ENABLE_REG  0x00
#define ATIME_REG   0x01
#define CONTROL_REG 0x0F
#define ID_REG      0x12
#define CDATA_REG   0x14
#define ENABLE_PON  0x01
#define ENABLE_AEN  0x02
#define ATIME_VALUE 0xC0      // 154 ms integration
#define GAIN_VALUE  0x00      // 1x gain

const uint8_t  N_SAMPLES = 30;     // readings per class
const uint16_t SAMPLE_MS = 160;    // one reading per integration period
const uint16_t NO_OBJECT_C_MIN = 20;

// ---------------- classes ----------------
const uint8_t K_EMPTY = 0, K_RED = 1, K_YEL = 2, K_BLK = 3;
const char* const K_NAME[4] = {"EMPTY", "RED", "YELLOW", "BLACK"};

// statistics per class: R, G/R, B/R, C  (min, max, running mean and M2 for the standard deviation)
float sMin[4][4], sMax[4][4], sMean[4][4], sM2[4][4];
uint8_t sN[4];
bool sSat[4];

// thresholds (start at the firmware's current values)
uint16_t BLACK_R_THRESHOLD = 58;
float EMPTY_GR_MIN  = 1.25;
float EMPTY_BR_MIN  = 1.15;
float YELLOW_GR_MIN = 0.48;
float YELLOW_BR_MAX = 0.40;
bool computed = false;

void printClass(uint8_t k);   // defined further down
void selfCheck();

// ---------------- I2C helpers ----------------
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
  uint16_t lo = Wire.read();
  uint16_t hi = Wire.read();
  return (hi << 8) | lo;
}
void initSensor() {
  write8(ENABLE_REG, ENABLE_PON);
  delay(3);
  write8(ENABLE_REG, ENABLE_PON | ENABLE_AEN);
  write8(ATIME_REG, ATIME_VALUE);
  write8(CONTROL_REG, GAIN_VALUE);
  delay(200);   // let the first full integration finish
}
void getRGBC(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c) {
  c = read16(CDATA_REG);
  r = read16(CDATA_REG + 2);
  g = read16(CDATA_REG + 4);
  b = read16(CDATA_REG + 6);
}

// ---------------- the firmware's decision rules, with the current thresholds ----------------
// returns 0 empty, 1 black, 2 yellow, 3 red, 4 unknown, 5 saturated
uint8_t classify(uint16_t r, uint16_t g, uint16_t b, uint16_t c) {
  if (c < NO_OBJECT_C_MIN) return 0;
  if (c >= 65000) return 5;
  if (r == 0) return 1;
  float gr = (float)g / r, br = (float)b / r;
  if (r < BLACK_R_THRESHOLD && gr > EMPTY_GR_MIN && br > EMPTY_BR_MIN) return 0;
  if (r < BLACK_R_THRESHOLD) return 1;
  if (gr > YELLOW_GR_MIN && br < YELLOW_BR_MAX) return 2;
  if (gr < YELLOW_GR_MIN) return 3;
  return 4;
}
const char* const C_NAME[6] = {"NO OBJECT", "BLACK", "YELLOW", "RED", "UNKNOWN", "SATURATED"};

// ---------------- statistics ----------------
void clearClass(uint8_t k) {
  for (uint8_t j = 0; j < 4; j++) { sMin[k][j] = 1e9; sMax[k][j] = -1e9; sMean[k][j] = 0; sM2[k][j] = 0; }
  sN[k] = 0; sSat[k] = false;
}
void addValue(uint8_t k, uint8_t j, float v) {       // Welford update, sN[k] already incremented
  if (v < sMin[k][j]) sMin[k][j] = v;
  if (v > sMax[k][j]) sMax[k][j] = v;
  float d = v - sMean[k][j];
  sMean[k][j] += d / sN[k];
  sM2[k][j] += d * (v - sMean[k][j]);
}
float sdev(uint8_t k, uint8_t j) { return sN[k] > 1 ? sqrt(sM2[k][j] / (sN[k] - 1)) : 0; }

void capture(uint8_t k) {
  clearClass(k);
  computed = false;
  Serial.print(F("\nCapturing ")); Serial.print(K_NAME[k]);
  Serial.println(F(" in 2 s. Keep it in place; nudge and tilt it slightly while the dots run."));
  delay(2000);
  uint16_t r, g, b, c;
  getRGBC(r, g, b, c);                // discard one reading taken mid-move
  delay(SAMPLE_MS);
  while (sN[k] < N_SAMPLES) {
    getRGBC(r, g, b, c);
    if (c >= 65000) sSat[k] = true;
    float rr = r > 0 ? r : 1;
    sN[k]++;
    addValue(k, 0, r);
    addValue(k, 1, g / rr);
    addValue(k, 2, b / rr);
    addValue(k, 3, c);
    Serial.print('.');
    delay(SAMPLE_MS);
  }
  Serial.println(F(" done"));
  printClass(k);
  if (sSat[k]) Serial.println(F("  WARNING: the sensor saturated. Raise the sensor or shade it, then capture again."));
}

void printClass(uint8_t k) {
  Serial.print(F("  ")); Serial.print(K_NAME[k]); Serial.print(F("  n=")); Serial.println(sN[k]);
  if (!sN[k]) return;
  const char* const lab[4] = {"R  ", "G/R", "B/R", "C  "};
  for (uint8_t j = 0; j < 4; j++) {
    uint8_t d = (j == 1 || j == 2) ? 3 : 0;
    Serial.print(F("    ")); Serial.print(lab[j]);
    Serial.print(F("  min ")); Serial.print(sMin[k][j], d);
    Serial.print(F("  max ")); Serial.print(sMax[k][j], d);
    Serial.print(F("  mean ")); Serial.print(sMean[k][j], d);
    Serial.print(F("  sd ")); Serial.println(sdev(k, j), 3);
  }
}

// gap check: "low" class must stay below "high" class; prints the margin and returns false on overlap
bool gapReport(const __FlashStringHelper* what, float lowMax, float highMin, float thr) {
  Serial.print(F("  ")); Serial.print(what);
  Serial.print(F(": ")); Serial.print(lowMax, 3); Serial.print(F(" | ")); Serial.print(thr, 3);
  Serial.print(F(" | ")); Serial.print(highMin, 3);
  if (highMin <= lowMax) { Serial.println(F("   OVERLAP - these two cannot be separated this way")); return false; }
  float gap = (highMin - lowMax) / highMin * 100.0;
  Serial.print(F("   gap ")); Serial.print(gap, 0); Serial.print(F(" %"));
  Serial.println(gap < 10 ? F("  (tight: check the lighting and sensor height)") : F("  ok"));
  return true;
}

void compute() {
  for (uint8_t k = 0; k < 4; k++) {
    if (sN[k] < N_SAMPLES) {
      Serial.print(F("\nCapture ")); Serial.print(K_NAME[k]); Serial.println(F(" first (e, r, y, k)."));
      return;
    }
  }
  Serial.println(F("\nThresholds (low class max | threshold | high class min):"));
  bool ok = true;

  // 1) black vs the coloured blocks on R: halfway between black's brightest red and the dimmest red/yellow block
  float colMinR = min(sMin[K_RED][0], sMin[K_YEL][0]);
  BLACK_R_THRESHOLD = (uint16_t)((sMax[K_BLK][0] + colMinR) / 2.0 + 0.5);
  ok &= gapReport(F("R,   black < thr < red/yellow"), sMax[K_BLK][0], colMinR, BLACK_R_THRESHOLD);

  // the empty pad must also read below the R threshold, or rule 1 never fires
  if (sMax[K_EMPTY][0] >= BLACK_R_THRESHOLD) {
    Serial.print(F("  WARNING: the empty pad reaches R = ")); Serial.print(sMax[K_EMPTY][0], 0);
    Serial.println(F(", above the threshold. Something in view is reflecting light (shade the pad)."));
    ok = false;
  }

  // 2) empty vs black on the two ratios
  EMPTY_GR_MIN = (sMax[K_BLK][1] + sMin[K_EMPTY][1]) / 2.0;
  EMPTY_BR_MIN = (sMax[K_BLK][2] + sMin[K_EMPTY][2]) / 2.0;
  ok &= gapReport(F("G/R, black < thr < empty    "), sMax[K_BLK][1], sMin[K_EMPTY][1], EMPTY_GR_MIN);
  ok &= gapReport(F("B/R, black < thr < empty    "), sMax[K_BLK][2], sMin[K_EMPTY][2], EMPTY_BR_MIN);

  // 3) red vs yellow on G/R
  YELLOW_GR_MIN = (sMax[K_RED][1] + sMin[K_YEL][1]) / 2.0;
  ok &= gapReport(F("G/R, red < thr < yellow     "), sMax[K_RED][1], sMin[K_YEL][1], YELLOW_GR_MIN);

  // 4) yellow's B/R ceiling: its highest reading plus a margin of 3 sd (at least 0.05)
  float m = max(0.05f, 3.0f * sdev(K_YEL, 2));
  YELLOW_BR_MAX = sMax[K_YEL][2] + m;
  Serial.print(F("  B/R, yellow ceiling: max ")); Serial.print(sMax[K_YEL][2], 3);
  Serial.print(F(" + margin ")); Serial.print(m, 3); Serial.print(F(" = ")); Serial.println(YELLOW_BR_MAX, 3);

  computed = true;
  selfCheck();

  Serial.println(F("\n----- paste these over the thresholds in ITR_Diverter.ino -----"));
  Serial.print(F("const uint16_t BLACK_R_THRESHOLD  = ")); Serial.print(BLACK_R_THRESHOLD); Serial.println(F(";"));
  Serial.print(F("const float EMPTY_GR_MIN = ")); Serial.print(EMPTY_GR_MIN, 3); Serial.println(F(";"));
  Serial.print(F("const float EMPTY_BR_MIN = ")); Serial.print(EMPTY_BR_MIN, 3); Serial.println(F(";"));
  Serial.print(F("const float YELLOW_GR_MIN = ")); Serial.print(YELLOW_GR_MIN, 3); Serial.println(F(";"));
  Serial.print(F("const float YELLOW_BR_MAX = ")); Serial.print(YELLOW_BR_MAX, 3); Serial.println(F(";"));
  Serial.println(F("----------------------------------------------------------------"));
  if (!ok) Serial.println(F("Some classes overlap or are tight: fix the setup and recapture before trusting these."));
  Serial.println(F("Send t to test them live before you paste."));
}

// classify each class's own mean values with the new thresholds, as a quick sanity check
void selfCheck() {
  const uint8_t want[4] = {0, 3, 2, 1};   // empty -> NO OBJECT, red -> RED, yellow -> YELLOW, black -> BLACK
  Serial.println(F("\nCheck on the captured means:"));
  for (uint8_t k = 0; k < 4; k++) {
    float r = sMean[k][0];
    uint16_t R = (uint16_t)(r + 0.5), G = (uint16_t)(sMean[k][1] * r + 0.5), B = (uint16_t)(sMean[k][2] * r + 0.5);
    uint16_t C = (uint16_t)(sMean[k][3] + 0.5);
    uint8_t got = classify(R, G, B, C);
    Serial.print(F("  ")); Serial.print(K_NAME[k]); Serial.print(F(" -> ")); Serial.print(C_NAME[got]);
    Serial.println(got == want[k] ? F("  ok") : F("  WRONG"));
  }
}

void liveTest() {
  Serial.println(computed ? F("\nLive test with the NEW thresholds. Send any key to stop.")
                          : F("\nLive test with the firmware's CURRENT thresholds. Send any key to stop."));
  while (Serial.available()) Serial.read();
  uint16_t r, g, b, c;
  while (!Serial.available()) {
    getRGBC(r, g, b, c);
    uint8_t col = classify(r, g, b, c);
    Serial.print(C_NAME[col]);
    Serial.print(F("   R:")); Serial.print(r); Serial.print(F(" G:")); Serial.print(g);
    Serial.print(F(" B:")); Serial.print(b); Serial.print(F(" C:")); Serial.print(c);
    if (r > 0) {
      Serial.print(F("   G/R:")); Serial.print((float)g / r, 3);
      Serial.print(F(" B/R:")); Serial.print((float)b / r, 3);
    }
    Serial.println();
    delay(SAMPLE_MS);
  }
  while (Serial.available()) Serial.read();
  Serial.println(F("stopped"));
}

void help() {
  Serial.println(F("\nTCS34725 calibration (154 ms, 1x gain, same as the diverter firmware)"));
  Serial.println(F("  e empty pad   r red   y yellow   k black   (30 readings each)"));
  Serial.println(F("  c compute + print thresholds   t live test   s stats   x clear   ? help"));
  Serial.print(F("  captured: "));
  for (uint8_t k = 0; k < 4; k++) { Serial.print(K_NAME[k]); Serial.print(sN[k] >= N_SAMPLES ? F(" yes  ") : F(" no  ")); }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
  uint8_t id = read8(ID_REG);
  if (id == 0x44 || id == 0x4D) {
    Serial.println(F("TCS34725 found"));
  } else {
    Serial.print(F("TCS34725 not found (ID 0x")); Serial.print(id, HEX);
    Serial.println(F("). Check SDA->A4, SCL->A5, 5V and GND, then reset."));
    while (1) {}
  }
  initSensor();
  for (uint8_t k = 0; k < 4; k++) clearClass(k);
  help();
}

void loop() {
  if (!Serial.available()) return;
  char ch = Serial.read();
  switch (ch) {
    case 'e': capture(K_EMPTY); break;
    case 'r': capture(K_RED); break;
    case 'y': capture(K_YEL); break;
    case 'k': capture(K_BLK); break;
    case 'c': compute(); break;
    case 't': liveTest(); break;
    case 's': for (uint8_t k = 0; k < 4; k++) printClass(k); break;
    case 'x': for (uint8_t k = 0; k < 4; k++) clearClass(k); computed = false; Serial.println(F("cleared")); break;
    case '?': help(); break;
    default: break;   // ignore newlines and anything else
  }
}
