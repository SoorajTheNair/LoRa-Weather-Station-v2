/*
  ============================================================================
   WIND VANE — AS5600 (vane angle) + QMC5883L (tower heading)
   Board: ESP8266 (NodeMCU / Wemos D1 mini). Also builds on ESP32.
  ============================================================================

   HOW IT WORKS
   ------------
   The two sensors never talk to each other. The ESP reads both and adds:

       wind direction = tower heading  +  vane angle  +  C

     tower heading  from the QMC5883L: which way the tower is facing.
                    It changes when you move/rotate the station, and the
                    magnetometer measures that change for you automatically.
     vane angle     from the AS5600: where the arrow points relative to
                    the tower.
     C              ONE fixed number that absorbs every mechanical offset:
                    how the magnet was glued, how each board is mounted,
                    and the axis conventions of both chips. It depends only
                    on how the station is BUILT, not where it STANDS, so it
                    is measured once and saved in flash.

   So you calibrate ONCE. After that you can move the station anywhere and
   it reports the right direction. Recalibrate only if you take the magnet,
   the shaft, or either sensor board apart.

   The output is the meteorological wind direction: the direction the wind
   blows FROM. The arrow's nose points into the wind, so it equals the
   arrow's bearing.

   WIRING (both sensors share the same two I2C wires)
   ------
     ESP8266 D2 (GPIO4) -> SDA of AS5600 and QMC5883L
     ESP8266 D1 (GPIO5) -> SCL of AS5600 and QMC5883L
     3V3 -> VCC of both, GND -> GND of both
     AS5600 DIR pin -> GND   (a floating DIR pin can flip the direction!)
     Twist SDA with SCL, and 3V3 with GND, along the 20 cm run.
     Keep the ESP8266 and its USB/power cable at least 5 cm from the
     QMC5883L. Wi-Fi current bursts make magnetic fields of their own.

   ONE-TIME CALIBRATION (Serial Monitor, 115200 baud, line ending "Newline")
   --------------------
     m        Magnetometer. Tape the vane to the tower, keep it level, turn
              the WHOLE station slowly clockwise for 1–1.5 turns (25 s).
     v        Vane direction. Hold the tower still, turn the vane by hand
              clockwise about a quarter turn (6 s).
     t 123    Reference. Tape the arrow pointing at something whose TRUE
              bearing you know (e.g. measured on Google Maps), then type
              t and that bearing. Use  n 123  instead if your bearing is
              magnetic (e.g. from a phone compass set to magnetic north).
     d -0.5   (optional) Set magnetic declination, east positive. Look it
              up for your town on the NOAA magnetic field calculator.
              Set this BEFORE the t step.

   OTHER COMMANDS
     s   status        r   raw data on/off        h   help
     X   erase all calibration
  ============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>

// ---------------- pins ----------------
#if defined(ESP8266)
const int PIN_SDA = 4;   // D2
const int PIN_SCL = 5;   // D1
#elif defined(ESP32)
const int PIN_SDA = 21;
const int PIN_SCL = 22;
#else
#error "Set PIN_SDA and PIN_SCL for your board"
#endif

// ---------------- I2C addresses and registers ----------------
const uint8_t AS5600_ADDR = 0x36;
const uint8_t AS_STATUS   = 0x0B;   // bit5 magnet detected, bit4 too weak, bit3 too strong
const uint8_t AS_RAWANG   = 0x0C;   // 12-bit raw angle, 2 bytes
const uint8_t AS_AGC      = 0x1A;
const uint8_t AS_MAGN     = 0x1B;   // 12-bit magnitude, 2 bytes

const uint8_t QMC_ADDR    = 0x0D;
const uint8_t QMC_DATA    = 0x00;   // X lsb, X msb, Y lsb, Y msb, Z lsb, Z msb
const uint8_t QMC_STATUS  = 0x06;   // bit0 data ready, bit1 overflow
const uint8_t QMC_CTRL1   = 0x09;
const uint8_t QMC_CTRL2   = 0x0A;
const uint8_t QMC_SETRST  = 0x0B;
const uint8_t QMC_CHIPID  = 0x0D;   // reads 0xFF on a genuine QMC5883L

// ---------------- timing and filters ----------------
const uint32_t SAMPLE_MS   = 100;    // read sensors at 10 Hz
const uint32_t PRINT_MS    = 1000;   // print once per second
const float    K_TOWER     = 0.01f;  // tower heading filter, ~10 s
const float    K_WIND      = 0.30f;  // wind direction filter, ~0.3 s
const float    JUMP_DEG    = 20.0f;  // tower turned more than this ...
const int      JUMP_COUNT  = 30;     // ... for 3 s -> re-acquire heading

const float D2R = 0.017453293f;
const float R2D = 57.29577951f;

// ---------------- calibration stored in flash ----------------
const uint32_t CAL_MAGIC = 0x57564E32;   // "WVN2"
const uint8_t  DONE_MAG  = 1, DONE_VANE = 2, DONE_REF = 4;

struct Calibration {
  uint32_t magic;
  float    magOffX, magOffY;       // hard-iron offsets, raw counts
  float    magScaleX, magScaleY;   // soft-iron scale factors
  float    offsetC;                // the single combined offset, degrees
  float    declination;            // degrees, east positive
  int8_t   magSign;                // +1 or -1: makes tower heading clockwise
  int8_t   vaneSign;               // +1 or -1: makes vane angle clockwise
  uint8_t  done;                   // which calibration steps are complete
  uint8_t  reserved;
};
Calibration cal;

// ---------------- runtime state ----------------
bool  haveVane = false, haveMag = false;
bool  rawMode = false;
float towerC = 1, towerS = 0;  bool towerInit = false;  int towerJump = 0;
float windC  = 1, windS  = 0;  bool windInit  = false;
float lastVane = 0, lastTowerRaw = 0;
bool  vaneOk = false, magOk = false, magOverflow = false;
uint8_t lastAsStatus = 0;
uint32_t tSample = 0, tPrint = 0;
char  lineBuf[40];  uint8_t lineLen = 0;

// ============================================================================
//  small helpers
// ============================================================================
float wrap360(float a) {
  a = fmodf(a, 360.0f);
  if (a < 0) a += 360.0f;
  return a;
}

// signed difference a - b, in (-180, 180]
float angDiff(float a, float b) {
  float d = wrap360(a - b);
  if (d > 180.0f) d -= 360.0f;
  return d;
}

const char* compassPoint(float deg) {
  static const char* pts[16] = {"N","NNE","NE","ENE","E","ESE","SE","SSE",
                                "S","SSW","SW","WSW","W","WNW","NW","NNW"};
  int i = (int)((wrap360(deg) + 11.25f) / 22.5f) % 16;
  return pts[i];
}

bool i2cWrite8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void countdown(int seconds) {
  for (int i = seconds; i > 0; i--) {
    Serial.printf("  starting in %d...\n", i);
    delay(1000);
  }
  Serial.println(F("  GO"));
}

// ============================================================================
//  flash storage
// ============================================================================
void setDefaults() {
  cal.magic = CAL_MAGIC;
  cal.magOffX = 0;  cal.magOffY = 0;
  cal.magScaleX = 1; cal.magScaleY = 1;
  cal.offsetC = 0;  cal.declination = 0;
  cal.magSign = 1;  cal.vaneSign = 1;
  cal.done = 0;     cal.reserved = 0;
}

void loadCal() {
  EEPROM.get(0, cal);
  bool bad = (cal.magic != CAL_MAGIC) ||
             isnan(cal.magOffX) || isnan(cal.magOffY) ||
             isnan(cal.magScaleX) || isnan(cal.magScaleY) ||
             isnan(cal.offsetC) || isnan(cal.declination) ||
             (cal.magSign != 1 && cal.magSign != -1) ||
             (cal.vaneSign != 1 && cal.vaneSign != -1);
  if (bad) setDefaults();
}

void saveCal() {
  cal.magic = CAL_MAGIC;
  EEPROM.put(0, cal);
  EEPROM.commit();
  Serial.println(F("  saved to flash."));
}

// ============================================================================
//  AS5600 — vane angle
// ============================================================================
bool readVane(float &deg) {
  uint8_t b[2];
  if (!i2cRead(AS5600_ADDR, AS_RAWANG, b, 2)) return false;
  uint16_t raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];
  deg = raw * (360.0f / 4096.0f);
  return true;
}

void printMagnetStatus() {
  uint8_t st, agc, m[2];
  if (!i2cRead(AS5600_ADDR, AS_STATUS, &st, 1) ||
      !i2cRead(AS5600_ADDR, AS_AGC, &agc, 1) ||
      !i2cRead(AS5600_ADDR, AS_MAGN, m, 2)) {
    Serial.println(F("  AS5600: no response"));
    return;
  }
  uint16_t mag = ((uint16_t)(m[0] & 0x0F) << 8) | m[1];
  Serial.printf("  AS5600: magnet %s%s%s   AGC=%u  magnitude=%u\n",
                (st & 0x20) ? "detected" : "NOT detected",
                (st & 0x10) ? ", TOO WEAK - move magnet closer" : "",
                (st & 0x08) ? ", TOO STRONG - move magnet away" : "",
                agc, mag);
  Serial.println(F("          (at 3.3 V aim for AGC near 64, the middle of 0-128)"));
}

// ============================================================================
//  QMC5883L — tower heading
// ============================================================================
bool initMag() {
  uint8_t id;
  if (!i2cRead(QMC_ADDR, QMC_CHIPID, &id, 1)) return false;
  if (id != 0xFF) Serial.printf("  note: QMC chip id 0x%02X (expected 0xFF) - may be a clone\n", id);
  i2cWrite8(QMC_ADDR, QMC_CTRL2, 0x80);       // soft reset
  delay(10);
  i2cWrite8(QMC_ADDR, QMC_SETRST, 0x01);      // recommended set/reset period
  // OSR 512 (00) | range 8 gauss (01) | 50 Hz (01) | continuous (01)
  return i2cWrite8(QMC_ADDR, QMC_CTRL1, 0x15);
}

bool readMag(int16_t &x, int16_t &y, int16_t &z, bool &overflow) {
  uint8_t st, b[6];
  if (!i2cRead(QMC_ADDR, QMC_STATUS, &st, 1)) return false;
  if (!i2cRead(QMC_ADDR, QMC_DATA, b, 6)) return false;
  x = (int16_t)(b[0] | (b[1] << 8));
  y = (int16_t)(b[2] | (b[3] << 8));
  z = (int16_t)(b[4] | (b[5] << 8));
  overflow = st & 0x02;
  return true;
}

// heading of the tower in the sensor's own convention, 0-360
float towerRaw(int16_t x, int16_t y) {
  float fx = (x - cal.magOffX) * cal.magScaleX;
  float fy = (y - cal.magOffY) * cal.magScaleY;
  return wrap360(atan2f(fy, fx) * R2D);
}

float towerHeadingFiltered() {
  return wrap360(atan2f(towerS, towerC) * R2D);
}

void updateTower(float h) {
  float c = cosf(h * D2R), s = sinf(h * D2R);
  if (!towerInit) { towerC = c; towerS = s; towerInit = true; return; }
  if (fabsf(angDiff(h, towerHeadingFiltered())) > JUMP_DEG) {
    // the whole station has been turned or moved: re-acquire quickly
    if (++towerJump > JUMP_COUNT) {
      towerC = c; towerS = s; towerJump = 0;
      Serial.println(F("# tower moved - heading re-acquired"));
    }
    return;
  }
  towerJump = 0;
  towerC += K_TOWER * (c - towerC);
  towerS += K_TOWER * (s - towerS);
}

// ============================================================================
//  the core formula
// ============================================================================
float windMagnetic(float towerRawDeg, float vaneDeg) {
  return wrap360(cal.magSign * towerRawDeg + cal.vaneSign * vaneDeg + cal.offsetC);
}

void updateWind(float w) {
  float c = cosf(w * D2R), s = sinf(w * D2R);
  if (!windInit) { windC = c; windS = s; windInit = true; return; }
  windC += K_WIND * (c - windC);
  windS += K_WIND * (s - windS);
}

// ============================================================================
//  calibration step 1 — magnetometer
// ============================================================================
void calibrateMag() {
  if (!haveMag) { Serial.println(F("  QMC5883L not found.")); return; }
  Serial.println(F("\n=== STEP 1: MAGNETOMETER ==="));
  Serial.println(F("  - Tape the vane to the tower so it cannot swing."));
  Serial.println(F("  - Keep the station level, away from steel, laptops and phones."));
  Serial.println(F("  - Turn the WHOLE station slowly CLOCKWISE (seen from above),"));
  Serial.println(F("    1 to 1.5 full turns over 25 seconds."));
  countdown(5);

  const int N = 500;
  static int16_t xs[N], ys[N];
  int n = 0;
  uint32_t t0 = millis(), tDot = t0;
  while (millis() - t0 < 25000UL && n < N) {
    int16_t x, y, z; bool ov;
    if (readMag(x, y, z, ov)) { xs[n] = x; ys[n] = y; n++; }
    if (millis() - tDot > 2500) {
      tDot = millis();
      Serial.printf("  %lu s left\n", (unsigned long)((25000UL - (millis() - t0)) / 1000));
    }
    delay(50);
  }

  int16_t minX = 32767, maxX = -32768, minY = 32767, maxY = -32768;
  for (int i = 0; i < n; i++) {
    if (xs[i] < minX) minX = xs[i];
    if (xs[i] > maxX) maxX = xs[i];
    if (ys[i] < minY) minY = ys[i];
    if (ys[i] > maxY) maxY = ys[i];
  }
  float spanX = maxX - minX, spanY = maxY - minY;
  if (n < 100 || spanX < 800 || spanY < 800) {
    Serial.printf("  FAILED: span X=%.0f Y=%.0f from %d samples. Turn it a full circle\n"
                  "  and keep it away from steel. Calibration unchanged.\n", spanX, spanY, n);
    return;
  }

  Calibration backup = cal;
  cal.magOffX = (maxX + minX) / 2.0f;
  cal.magOffY = (maxY + minY) / 2.0f;
  float rx = spanX / 2.0f, ry = spanY / 2.0f, r = (rx + ry) / 2.0f;
  cal.magScaleX = r / rx;
  cal.magScaleY = r / ry;

  // how far, and which way, did the heading turn?
  float prev = towerRaw(xs[0], ys[0]), total = 0;
  for (int i = 1; i < n; i++) {
    float h = towerRaw(xs[i], ys[i]);
    total += angDiff(h, prev);
    prev = h;
  }
  if (fabsf(total) < 300.0f) {
    cal = backup;
    Serial.printf("  FAILED: only %.0f degrees of rotation seen. Turn at least one full\n"
                  "  circle. Calibration unchanged.\n", fabsf(total));
    return;
  }
  cal.magSign = (total > 0) ? 1 : -1;   // you turned clockwise, so make that positive
  cal.done |= DONE_MAG;
  cal.done &= ~DONE_REF;                // reference depends on these numbers
  towerInit = false;

  float ratio = (rx > ry ? rx / ry : ry / rx);
  Serial.printf("  offsets X=%.0f Y=%.0f  scales X=%.3f Y=%.3f  turned %.0f deg  sign %+d\n",
                cal.magOffX, cal.magOffY, cal.magScaleX, cal.magScaleY, total, cal.magSign);
  if (ratio > 1.25f)
    Serial.println(F("  warning: field is quite oval - check for steel or magnets nearby."));
  saveCal();
  Serial.println(F("  Step 1 done. Next: v  (and redo the t step afterwards)."));
}

// ============================================================================
//  calibration step 2 — which way the vane angle counts
// ============================================================================
void calibrateVane() {
  if (!haveVane) { Serial.println(F("  AS5600 not found.")); return; }
  Serial.println(F("\n=== STEP 2: VANE DIRECTION ==="));
  Serial.println(F("  - Hold the tower still."));
  Serial.println(F("  - Turn the VANE by hand CLOCKWISE (seen from above), about a"));
  Serial.println(F("    quarter turn, within 6 seconds."));
  countdown(3);

  float prev, total = 0;
  if (!readVane(prev)) { Serial.println(F("  AS5600 read failed.")); return; }
  uint32_t t0 = millis();
  while (millis() - t0 < 6000UL) {
    float a;
    if (readVane(a)) { total += angDiff(a, prev); prev = a; }
    delay(20);
  }
  if (fabsf(total) < 30.0f) {
    Serial.printf("  FAILED: vane only moved %.0f degrees. Try again.\n", fabsf(total));
    return;
  }
  cal.vaneSign = (total > 0) ? 1 : -1;
  cal.done |= DONE_VANE;
  cal.done &= ~DONE_REF;
  Serial.printf("  vane turned %.0f deg, sign %+d\n", total, cal.vaneSign);
  saveCal();
  Serial.println(F("  Step 2 done. Next: t <true bearing>  or  n <magnetic bearing>"));
}

// ============================================================================
//  calibration step 3 — the one fixed offset C
// ============================================================================
void setReference(float bearing, bool isTrue) {
  if ((cal.done & (DONE_MAG | DONE_VANE)) != (DONE_MAG | DONE_VANE)) {
    Serial.println(F("  Do steps m and v first."));
    return;
  }
  Serial.println(F("\n=== STEP 3: REFERENCE ==="));
  Serial.printf("  The arrow should be taped pointing at %.1f deg %s. Averaging 3 s...\n",
                bearing, isTrue ? "TRUE" : "MAGNETIC");

  float tc = 0, ts = 0, vc = 0, vs = 0;  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 3000UL) {
    int16_t x, y, z; bool ov; float a;
    if (readMag(x, y, z, ov) && readVane(a)) {
      float h = towerRaw(x, y);
      tc += cosf(h * D2R); ts += sinf(h * D2R);
      vc += cosf(a * D2R); vs += sinf(a * D2R);
      n++;
    }
    delay(30);
  }
  if (n < 20) { Serial.println(F("  FAILED: sensors not responding.")); return; }
  float towerAvg = wrap360(atan2f(ts, tc) * R2D);
  float vaneAvg  = wrap360(atan2f(vs, vc) * R2D);

  float magBearing = isTrue ? wrap360(bearing - cal.declination) : wrap360(bearing);
  cal.offsetC = wrap360(magBearing - cal.magSign * towerAvg - cal.vaneSign * vaneAvg);
  cal.done |= DONE_REF;
  windInit = false;
  Serial.printf("  combined offset C = %.1f deg\n", cal.offsetC);
  saveCal();
  Serial.println(F("  CALIBRATION COMPLETE. You can now move the station anywhere."));
  Serial.println(F("  Repeat only if you dismantle the magnet, shaft or sensor boards."));
}

// ============================================================================
//  status, help, commands
// ============================================================================
void printStatus() {
  Serial.println(F("\n--- STATUS ---"));
  Serial.printf("  AS5600 (0x36): %s    QMC5883L (0x0D): %s\n",
                haveVane ? "found" : "MISSING", haveMag ? "found" : "MISSING");
  if (haveVane) printMagnetStatus();
  Serial.printf("  calibration: magnetometer %s, vane %s, reference %s\n",
                (cal.done & DONE_MAG)  ? "done" : "NOT DONE",
                (cal.done & DONE_VANE) ? "done" : "NOT DONE",
                (cal.done & DONE_REF)  ? "done" : "NOT DONE");
  Serial.printf("  mag offsets %.0f/%.0f scales %.3f/%.3f signs mag %+d vane %+d\n",
                cal.magOffX, cal.magOffY, cal.magScaleX, cal.magScaleY,
                cal.magSign, cal.vaneSign);
  Serial.printf("  offset C %.1f deg, declination %.2f deg\n", cal.offsetC, cal.declination);
}

void printHelp() {
  Serial.println(F("\nCommands:"));
  Serial.println(F("  m          step 1: magnetometer calibration (turn whole station)"));
  Serial.println(F("  v          step 2: vane direction (turn vane clockwise)"));
  Serial.println(F("  t <deg>    step 3: arrow is pointing at this TRUE bearing"));
  Serial.println(F("  n <deg>    step 3: arrow is pointing at this MAGNETIC bearing"));
  Serial.println(F("  d <deg>    set declination, east positive (before step 3)"));
  Serial.println(F("  s          status      r   raw data on/off      h   help"));
  Serial.println(F("  X          erase all calibration"));
}

void handleLine(char* line) {
  while (*line == ' ') line++;
  if (*line == 0) return;
  char cmd = line[0];
  float arg = atof(line + 1);
  bool hasArg = false;
  for (char* p = line + 1; *p; p++) if ((*p >= '0' && *p <= '9') || *p == '-') { hasArg = true; break; }

  switch (cmd) {
    case 'm': calibrateMag(); break;
    case 'v': calibrateVane(); break;
    case 't': if (hasArg) setReference(arg, true);  else Serial.println(F("  usage: t 123")); break;
    case 'n': if (hasArg) setReference(arg, false); else Serial.println(F("  usage: n 123")); break;
    case 'd':
      if (!hasArg) { Serial.println(F("  usage: d -0.5")); break; }
      cal.declination = arg;
      Serial.printf("  declination set to %.2f deg\n", arg);
      saveCal();
      break;
    case 's': printStatus(); break;
    case 'r': rawMode = !rawMode; Serial.printf("  raw mode %s\n", rawMode ? "on" : "off"); break;
    case 'h': printHelp(); break;
    case 'X': setDefaults(); saveCal(); towerInit = windInit = false;
              Serial.println(F("  all calibration erased.")); break;
    default:  Serial.println(F("  unknown command - type h")); break;
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
}

void scanBus() {
  Serial.println(F("I2C scan:"));
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      found++;
      const char* name = "";
      if (a == 0x36) name = "AS5600";
      else if (a == 0x0D) name = "QMC5883L";
      else if (a == 0x1E) name = "HMC5883L - different chip, this sketch needs QMC5883L";
      else if (a == 0x2C) name = "QMC5883P - different chip, this sketch needs QMC5883L";
      else if (a == 0x76 || a == 0x77) name = "BME280";
      else if (a == 0x23 || a == 0x5C) name = "BH1750";
      Serial.printf("  0x%02X  %s\n", a, name);
    }
  }
  if (!found) Serial.println(F("  nothing found - check wiring and pull-ups"));
}

// ============================================================================
//  setup and loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n\nWind vane - AS5600 + QMC5883L"));

  EEPROM.begin(sizeof(Calibration) + 8);
  loadCal();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  scanBus();

  float dummy;
  haveVane = readVane(dummy);
  haveMag  = initMag();
  printStatus();
  if ((cal.done & (DONE_MAG | DONE_VANE | DONE_REF)) != (DONE_MAG | DONE_VANE | DONE_REF)) {
    Serial.println(F("\nNOT FULLY CALIBRATED - run m, then v, then t <bearing>."));
  }
  printHelp();
}

void loop() {
  pollSerial();
  uint32_t now = millis();

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;

    float a;
    vaneOk = haveVane && readVane(a);
    if (vaneOk) lastVane = a;
    if (haveVane) i2cRead(AS5600_ADDR, AS_STATUS, &lastAsStatus, 1);

    int16_t x, y, z; bool ov = false;
    magOk = haveMag && readMag(x, y, z, ov);
    magOverflow = ov;
    if (magOk) {
      lastTowerRaw = towerRaw(x, y);
      updateTower(lastTowerRaw);
      if (rawMode) Serial.printf("RAW x=%d y=%d z=%d vane=%.2f\n", x, y, z, lastVane);
    }
    if (vaneOk && magOk) updateWind(windMagnetic(towerHeadingFiltered(), lastVane));
  }

  if (!rawMode && now - tPrint >= PRINT_MS) {
    tPrint = now;
    float wMag  = wrap360(atan2f(windS, windC) * R2D);
    float wTrue = wrap360(wMag + cal.declination);
    float tower = wrap360(cal.magSign * towerHeadingFiltered());
    bool calibrated = (cal.done & (DONE_MAG | DONE_VANE | DONE_REF)) == (DONE_MAG | DONE_VANE | DONE_REF);

    Serial.printf("WIND %5.1f deg %-3s (mag %5.1f) | tower %5.1f | vane %5.1f",
                  wTrue, compassPoint(wTrue), wMag, tower, lastVane);
    if (!calibrated)           Serial.print(F(" | NOT CALIBRATED"));
    if (!vaneOk)               Serial.print(F(" | AS5600 ERROR"));
    else if (!(lastAsStatus & 0x20)) Serial.print(F(" | NO MAGNET"));
    else if (lastAsStatus & 0x10)    Serial.print(F(" | MAGNET WEAK"));
    else if (lastAsStatus & 0x08)    Serial.print(F(" | MAGNET STRONG"));
    if (!magOk)                Serial.print(F(" | QMC ERROR"));
    if (magOverflow)           Serial.print(F(" | QMC SATURATED"));
    Serial.println();
  }
}
