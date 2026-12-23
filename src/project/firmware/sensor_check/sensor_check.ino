/*
  sensor_check.ino  -  bench test of the rig sensors (USB only: no WiFi, no MQTT)
  -----------------------------------------------------------------------------
  Tests: FC-51 IR (rpm), MPU6050 (vibration), BME280 (air density).
  The HX711 load cell is optional: set USE_HX711 to 1 when it is fitted.

  Serial Monitor: 115200 baud, line ending "Newline". One report every 0.5 s.
  Commands (type + Enter):
    s  I2C scan     h  help
    a  ESC 1000 us (arming)   +/-  throttle 5 % steps (max 30 %)   0  stop
    t  tare load cell          c200  calibrate with a 200 g mass   (HX711 only)

  Wiring (same pins as esp32_twin_rig.ino):
    MPU6050  VCC 3V3, GND, SDA 21, SCL 22        (address 0x68)
    BME280   VCC 3V3, GND, SDA 21, SCL 22        (address 0x76 or 0x77)
    FC-51    VCC 3V3, GND, OUT 27
    ESC      signal 18, GND to ESP32 GND - never the red BEC wire
    HX711    DT 16, SCK 17 (optional)

  SAFETY: any ESC test WITHOUT the propeller.
*/
#define USE_HX711 1                           // 1 when the load cell + HX711 are fitted

#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>        // many "BME280" boards actually carry a BMP280 (no humidity)
#if USE_HX711
#include <HX711.h>
#endif

const int PIN_ESC = 18, PIN_IR = 27, PIN_HX_DT = 16, PIN_HX_SCK = 17;
const float THROTTLE_CAP = 0.30f;

Adafruit_BME280 bme;
Adafruit_BMP280 bmp;
int baro = 0;                                 // 0 none, 1 BME280, 2 BMP280
bool bmeOk = false, mpuOk = false;

bool baroInit() {
  if (bme.begin(0x76, &Wire) || bme.begin(0x77, &Wire)) baro = 1;
  else if (bmp.begin(0x76) || bmp.begin(0x77)) baro = 2;
  else baro = 0;
  return baro != 0;
}
float throttle = 0;
#if USE_HX711
HX711 scale;
bool hxOk = false;
float hxScale = 207.09f;                      // counts per gram, updated by 'c'
#endif

// ---------------------------------------------------------------- FC-51
volatile uint32_t lastEdgeUs = 0, periodUs = 0, edges = 0, ghosts = 0;
void IRAM_ATTR onMarker() {
  uint32_t now = micros(), dt = now - lastEdgeUs;
  if (dt < 1500) return;                                         // debounce (> 40 000 rpm impossible)
  if (periodUs && periodUs < 300000UL && dt < periodUs / 2) {    // far too soon after the last turn:
    ghosts++; return;                                            // flicker / stray bright patch, ignore
  }
  periodUs = dt; lastEdgeUs = now; edges++;
}

// ---------------------------------------------------------------- ESC
void escUs(int us) { ledcWrite(PIN_ESC, (uint32_t)(us / 20000.0f * 65535)); }

// ---------------------------------------------------------------- MPU6050 (raw registers)
bool mpuInit() {
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0x00);   // wake up
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();   // +-8 g
  return true;
}

// re-apply the +-8 g range if the sensor reset (brown-out, loose contact):
// a reset leaves it at +-2 g and every reading comes out 4x too large
void mpuKeepRange() {
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.endTransmission(false);
  if (Wire.requestFrom(0x68, 1) == 1 && Wire.read() != 0x10) {
    mpuInit();
    Serial.println("MPU   range lost (sensor reset) -> re-applied +-8 g");
  }
}

bool mpuRead(float a[3]) {
  Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission(false);
  if (Wire.requestFrom(0x68, 6) != 6) return false;
  for (int i = 0; i < 3; i++) { int16_t v = (Wire.read() << 8) | Wire.read(); a[i] = v * 9.80665f / 4096.0f; }
  return true;
}

void i2cScan() {
  Serial.print("I2C devices:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  // identify the Bosch chip at 0x76/0x77 (register 0xD0 = chip ID)
  for (uint8_t a = 0x76; a <= 0x77; a++) {
    Wire.beginTransmission(a); Wire.write(0xD0);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(a, (uint8_t)1) != 1) continue;
    uint8_t id = Wire.read();
    const char* name = id == 0x60 ? "BME280 (T, p, humidity)" : id == 0x58 ? "BMP280 (T, p only - no humidity)" :
                       (id == 0x56 || id == 0x57) ? "BMP280 sample (T, p only)" : id == 0x61 ? "BME680" : "unknown";
    Serial.printf("\n   chip at 0x%02X: ID 0x%02X = %s", a, id, name);
  }
  Serial.printf("   (%d found; expect 0x68 MPU6050 and 0x76/0x77 BME280)\n", n);
}

void help() {
  Serial.println("\ncommands: s scan | a arm | + / - throttle | 0 stop | h help"
#if USE_HX711
                 " | t tare | c<grams> calibrate"
#endif
  );
}

void setup() {
  Serial.begin(115200); delay(300);
  Serial.println("\n=== A2217 twin rig - sensor check ===");
  ledcAttach(PIN_ESC, 50, 16); escUs(1000);
  pinMode(PIN_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), onMarker, FALLING);
  Wire.begin(21, 22, 400000);
  i2cScan();
  mpuOk = mpuInit();
  bmeOk = baroInit();
#if USE_HX711
  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  hxOk = scale.wait_ready_timeout(1000);
  if (hxOk) { scale.set_scale(hxScale); scale.tare(20); }
#endif
  Serial.printf("init: MPU6050 %s | pressure sensor %s\n", mpuOk ? "OK" : "MISSING",
                baro == 1 ? "BME280" : baro == 2 ? "BMP280" : "MISSING");
  help();
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n'); cmd.trim();
  if (cmd == "s") i2cScan();
  else if (cmd == "h") help();
  else if (cmd == "a") { throttle = 0; escUs(1000); Serial.println("ESC: 1000 us (arming signal)"); }
  else if (cmd == "0") { throttle = 0; escUs(1000); Serial.println("ESC: stop"); }
  else if (cmd == "+" || cmd == "-") {
    throttle = constrain(throttle + (cmd == "+" ? 0.05f : -0.05f), 0.0f, THROTTLE_CAP);
    int us = throttle < 0.005f ? 1000 : 1100 + (int)(throttle * 840);   // Skywalker V2: 1100-1940 us
    escUs(us);
    Serial.printf("ESC: throttle %.0f %% (%d us)\n", throttle * 100, us);
  }
#if USE_HX711
  else if (cmd == "t" && hxOk) { scale.tare(20); Serial.println("load cell tared"); }
  else if (cmd.startsWith("c") && hxOk && cmd.length() > 1) {
    float grams = cmd.substring(1).toFloat();
    if (grams > 0) {
      scale.set_scale(1.0f);
      hxScale = scale.get_units(20) / grams; scale.set_scale(hxScale);
      Serial.printf("HX_SCALE = %.2f counts/g -> copy into esp32_twin_rig.ino\n", hxScale);
    }
  }
#endif
}

void loop() {
  handleSerial();
  static uint32_t lastRetry = 0;                    // hot-plug: keep looking for missing sensors
  if ((!mpuOk || !bmeOk) && millis() - lastRetry > 2000) {
    lastRetry = millis();
    if (!mpuOk && (mpuOk = mpuInit())) Serial.println("MPU6050 found");
    if (!bmeOk && (bmeOk = baroInit())) Serial.println(baro == 1 ? "BME280 found" : "BMP280 found (no humidity)");
    if (!mpuOk || !bmeOk) i2cScan();
  }
  static uint32_t last = 0;
  static float vMin = 1e9, vMax = -1e9;
  float a[3];
  if (mpuOk && mpuRead(a)) {                        // vibration spread between reports
    float m = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    vMin = fminf(vMin, m); vMax = fmaxf(vMax, m);
  }
  if (millis() - last < 500) return;
  last = millis();

  // FC-51
  noInterrupts(); uint32_t p = periodUs, le = lastEdgeUs, n = edges, g = ghosts; interrupts();
  float rpm = (p && micros() - le < 300000UL) ? 60.0e6f / p : 0;
  static uint32_t nPrev = 0, tPrev = 0; uint32_t tNow = millis();
  float rpmCnt = tPrev ? (n - nPrev) * 60000.0f / (tNow - tPrev) : 0;   // edges counted over the last print interval
  nPrev = n; tPrev = tNow;
  Serial.printf("FC-51 OUT=%d  edges=%lu  ghosts=%lu  rpm=%6.0f  rpm_count=%6.0f   %s\n", digitalRead(PIN_IR),
                (unsigned long)n, (unsigned long)g, rpm, rpmCnt,
                n ? "PASS (edges counted)" : "move the reflective tape past it: OUT must toggle");

  // MPU6050
  if (mpuOk) mpuKeepRange();
  if (mpuOk && mpuRead(a)) {
    float m = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    Serial.printf("MPU   ax %6.2f ay %6.2f az %6.2f |a| %5.2f m/s2  p-p %4.2f   %s\n", a[0], a[1], a[2], m,
                  vMax - vMin, fabsf(m - 9.81f) < 0.8f ? "PASS (~1 g at rest)" : "CHECK");
  } else Serial.println("MPU   MISSING - check 3V3, GND, SDA 21, SCL 22");
  vMin = 1e9; vMax = -1e9;

  // BME280 / BMP280 -> air density (moist air with humidity, dry air without; same as the twin firmware)
  if (bmeOk) {
    float T, P, H = NAN;
    if (baro == 1) { T = bme.readTemperature(); P = bme.readPressure(); H = bme.readHumidity(); }
    else           { T = bmp.readTemperature(); P = bmp.readPressure(); }
    float pv = isnan(H) ? 0.0f : H / 100.0f * 610.78f * expf(17.27f * T / (T + 237.3f));
    float rho = (P - pv) / (287.058f * (T + 273.15f)) + pv / (461.495f * (T + 273.15f));
    bool ok = rho > 1.05f && rho < 1.30f && P > 80000 && P < 110000;
    if (isnan(H))
      Serial.printf("BARO  BMP280  T %5.1f C  p %7.0f Pa  rho %.4f kg/m3 (dry air)   %s\n", T, P, rho, ok ? "PASS" : "CHECK");
    else
      Serial.printf("BARO  BME280  T %5.1f C  p %7.0f Pa  RH %4.1f %%  rho %.4f kg/m3   %s\n", T, P, H, rho, ok ? "PASS" : "CHECK");
  } else Serial.println("BARO  MISSING - check wiring (CSB to 3V3, SDO to GND)");

#if USE_HX711
  if (hxOk && scale.is_ready()) Serial.printf("LOAD  %7.1f g\n", scale.get_units(3));
  else Serial.println("LOAD  MISSING - HX711 not ready");
#endif
  Serial.println("----");
}
