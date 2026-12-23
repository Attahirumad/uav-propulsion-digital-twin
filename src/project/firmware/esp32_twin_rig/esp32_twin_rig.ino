/*
  esp32_twin_rig.ino  -  Physical side of the A2217 motor-propeller digital twin
  ------------------------------------------------------------------------------
  Physical -> digital : publishes telemetry JSON at 20 Hz over MQTT
  Digital  -> physical: obeys the twin's throttle limit / shutdown command

  Hardware (see ../../docs/WIRING.md)
    ESC signal  (Skywalker 40A V2)  GPIO 18   50 Hz servo PWM, stop 1000 us, throttle 1100-1940 us (Skywalker V2 default)
    FC-51 OUT   (IR, marker on bell) GPIO 27   falling edge = marker passes
    MPU6050     (I2C 0x68)          SDA 21 / SCL 22
    BME280      (I2C 0x76)          SDA 21 / SCL 22
    HX711       (load cell, bench validation only) DT 16 / SCK 17
    Battery     (100k / 20k divider: 2x10k in series) GPIO 34 (ADC1)

  Libraries: PubSubClient, ArduinoJson (v7), Adafruit BME280, HX711 (bogde)

  SAFETY: remove the propeller for the first power-up and ESC calibration.
  The motor only spins when ARMED by the operator AND a twin heartbeat is
  less than 1 s old. Any loss of WiFi, broker or twin -> throttle to zero.
*/
#include <WiFi.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>          // the rig's "BME280" board is really a BMP280 (chip ID 0x58)
#define USE_HX711 1                 // 1 when the load cell + HX711 are fitted (T_g is null otherwise)
#if USE_HX711
#include <HX711.h>
#endif
#include "secrets.h"            // WIFI_SSID, WIFI_PASS, MQTT_HOST, MQTT_PORT

// ----------------------------------------------------------------- identity
const char* ASSET_ID = "A2217-01";        // change to A2217-02 for the second unit
String T_TEL, T_CMD, T_TWIN, T_STATUS;

// ----------------------------------------------------------------- pins
#if CONFIG_IDF_TARGET_ESP32S3
// ESP32-S3 DevKit (spare board, 1 Dec): no GPIO 22/27/34; ADC only on GPIO 1-20; 19/20 are USB
const int PIN_ESC = 18, PIN_IR = 5, PIN_HX_DT = 16, PIN_HX_SCK = 17, PIN_VBAT = 4, PIN_SDA = 8, PIN_SCL = 9;
#else
const int PIN_ESC = 18, PIN_IR = 27, PIN_HX_DT = 16, PIN_HX_SCK = 17, PIN_VBAT = 34, PIN_SDA = 21, PIN_SCL = 22;
#endif
const int PULSES_PER_REV = 1;             // reflective markers on the bell
const float VBAT_SCALE = (100.0f + 20.0f) / 20.0f;   // 100k over 2x10k in series = 6.0 (calibrate!)
const float HX_SCALE = 207.09f;           // counts per gram, bench-calibrated 28 Nov 2026 with 45 g mass
const float HX_SIGN = -1.0f;              // 30 Nov live run: prop thrust read negative (-49 g at 10 %, -164 g at 20 %) -> flipped

// ----------------------------------------------------------------- ESC
const int ESC_STOP_US = 1000;                     // below the ESC's range: motor off / arming
const int ESC_MIN_US = 1100, ESC_MAX_US = 1940;  // Skywalker V2 default throttle range (manual)
#if CONFIG_IDF_TARGET_ESP32S3
const int LEDC_RES = 14, LEDC_FREQ = 50;  // 20 ms frame; S3 LEDC is limited to 14 bits (16 failed silently: no ESC pulse)
#else
const int LEDC_RES = 16, LEDC_FREQ = 50;  // 20 ms frame
#endif
const float SLEW_PER_S = 1.0f;            // max throttle change per second

WiFiClient net;
PubSubClient mqtt(net);
Adafruit_BME280 bme;
Adafruit_BMP280 bmp;
int baro = 0;                     // 0 none, 1 BME280, 2 BMP280 (no humidity)
#if USE_HX711
HX711 scale;
#endif
bool bmeOk = false, mpuOk = false, hxOk = false;

// ----------------------------------------------------------------- state
volatile uint32_t lastEdgeUs = 0, periodUs = 0, prevPeriodUs = 0, edgeCount = 0;
const float U_HARD_MAX = 0.20f;               // expo safety: the motor never goes above 20 % throttle (raise only for lab sweeps)
float uCmd = 0, uLimit = 0.30f, uApplied = 0;    // limit starts conservative until the twin speaks
bool armed = false;
uint32_t lastTwinMs = 0, lastCmdMs = 0, seq = 0, twinRx = 0;
volatile bool tareReq = false;               // set by {"tare":true} on /cmd, done in loop()
uint32_t tareCount = 0;
float hxLast = NAN; uint32_t hxLastMs = 0;   // latest load cell reading (HX711 gives 10/s, telemetry is 20/s)
String twinStatus = "UNKNOWN";

// vibration accumulator (AC rms of |a| over the publish window)
double vSum = 0, vSum2 = 0; uint32_t vN = 0;
uint32_t loopN = 0, mpuFail = 0;
uint32_t tMqtt = 0, tMpu = 0, tPub = 0, tConn = 0, tCtl = 0, tGap = 0, loopEndUs = 0;  // diagnostics: max us per loop section

void IRAM_ATTR onMarker() {
  uint32_t now = micros();
  uint32_t dt = now - lastEdgeUs;
  if (dt < 1500) return;            // debounce: > 40 000 rpm is impossible here
  if (periodUs && periodUs < 300000UL && dt < periodUs / 2) return;   // ghost edge (flicker / stray
                                    // bright patch ~3 ms after the marker, seen 29 Nov): ignore
  prevPeriodUs = periodUs; periodUs = dt; lastEdgeUs = now; edgeCount++;
}

void escWriteUs(int us) {
  uint32_t duty = (uint32_t)((us / 20000.0f) * ((1 << LEDC_RES) - 1));
  ledcWrite(PIN_ESC, duty);
}

// ledcWrite blocks ~40 ms on this core (waits for the PWM cycle), so the ESC pulse is
// updated by its own task, once per 20 ms frame and only when it changes. loop() just sets escUsTarget.
volatile int escUsTarget = 1000;
void escTask(void*) {
  int last = -1;
  for (;;) {
    int us = escUsTarget;
    if (us != last) { escWriteUs(us); last = us; }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

float rpmNow() {
  static float lastGood = 0.0f;
  noInterrupts(); uint32_t p = periodUs, pp = prevPeriodUs, last = lastEdgeUs; interrupts();
  if (p == 0 || (micros() - last) > 300000UL) { lastGood = 0.0f; return 0.0f; }   // no pulse for 300 ms
  // trust a period only when the turn before roughly agrees: on a start from rest the first
  // ghost edge (3 ms after the marker) gets through the half-turn filter and would read ~16 000 rpm.
  // Agreement window 0.5-2x (not tighter: a hard coast-down changes the period ~30 % per turn)
  if (pp == 0 || p * 2 < pp || p > pp * 2) return lastGood;     // ghost is ~10x off; real decel < 2x per turn
  lastGood = 60.0e6f / (p * PULSES_PER_REV);
  return lastGood;
}

// ------------------------------------------------------------- MPU6050 (raw)
bool mpuInit() {
  Wire.beginTransmission(0x68); Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;                  // wake up
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();  // +-8 g
  Wire.beginTransmission(0x68); Wire.write(0x1A); Wire.write(0x01); Wire.endTransmission();  // DLPF 184 Hz
  return true;
}

// re-apply the +-8 g range if the sensor reset (brown-out, vibration on a
// loose contact): a reset leaves it at +-2 g and readings come out 4x too large
void mpuKeepRange() {
  Wire.beginTransmission(0x68); Wire.write(0x1C); Wire.endTransmission(false);
  if (Wire.requestFrom(0x68, 1) == 1 && Wire.read() != 0x10) mpuInit();
}

void mpuSample() {
  Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission(false);
  if (Wire.requestFrom(0x68, 6) != 6) { mpuFail++; return; }
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  const float g = 9.80665f / 4096.0f;                             // +-8 g range
  float a = sqrtf((ax * g) * (ax * g) + (ay * g) * (ay * g) + (az * g) * (az * g));
  vSum += a; vSum2 += (double)a * a; vN++;
}

// ------------------------------------------------------------- MQTT
void onMessage(char* topic, byte* payload, unsigned int len) {
  JsonDocument d;
  if (deserializeJson(d, payload, len)) return;
  String t(topic);
  if (t == T_TWIN) {                                              // digital -> physical
    uLimit = constrain(d["u_limit"] | uLimit, 0.0f, 1.0f);
    twinStatus = (const char*)(d["status"] | "UNKNOWN");
    lastTwinMs = millis(); twinRx++;
  } else if (t == T_CMD) {                                        // operator via the twin app
    uCmd = constrain(d["throttle"] | uCmd, 0.0f, 1.0f);
    if (d["arm"].is<bool>()) {
      bool want = d["arm"];
      bool twinAlive = (millis() - lastTwinMs) < 1000;
      if (want && !armed && uApplied < 0.02f && twinAlive) armed = true;   // zero throttle + twin online
      if (!want) armed = false;
    }
    if (d["tare"] | false) tareReq = true;                         // zero the load cell (motor stopped only)
    lastCmdMs = millis();
  }
}

void wifiScan() {                              // boot diagnostic: is the hotspot visible (2.4 GHz only)?
  int n = WiFi.scanNetworks();
  bool seen = false;
  Serial.printf("WiFi scan: %d networks\n", n);
  for (int i = 0; i < n; i++) {
    bool me = WiFi.SSID(i) == WIFI_SSID; seen |= me;
    Serial.printf("  %s ch%d %ddBm%s\n", WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i), me ? "   <-- target" : "");
  }
  if (!seen) Serial.println("  target WiFi NOT visible: hotspot off, set to 5 GHz, or name differs from secrets.h");
  WiFi.scanDelete();
}

void ensureConnected() {
  static uint32_t lastBegin = 0; static int lastSt = -1;
  int st = WiFi.status();
  if (st != lastSt) { Serial.printf("WiFi status %d%s\n", st, st == WL_CONNECTED ? "  connected, IP " : "");
                      if (st == WL_CONNECTED) Serial.println(WiFi.localIP()); lastSt = st; }
  if (st != WL_CONNECTED) {
    if (lastBegin == 0 || millis() - lastBegin > 15000) {   // let each attempt finish (no re-begin while connecting)
      WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); lastBegin = millis();
    }
    return;
  }
  if (!mqtt.connected()) {
    String cid = String("rig-") + ASSET_ID;
    net.setNoDelay(true);                                         // send each telemetry packet at once
    if (mqtt.connect(cid.c_str(), T_STATUS.c_str(), 1, true, "offline")) {   // LWT
      mqtt.publish(T_STATUS.c_str(), "online", true);
      mqtt.subscribe(T_CMD.c_str(), 1);
      mqtt.subscribe(T_TWIN.c_str(), 1);
      Serial.println("MQTT connected");
    } else Serial.printf("MQTT connect failed, state %d (broker running? firewall?)\n", mqtt.state());
  }
}

// ------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  T_TEL = String("uavtwin/") + ASSET_ID + "/telemetry";
  T_CMD = String("uavtwin/") + ASSET_ID + "/cmd";
  T_TWIN = String("uavtwin/") + ASSET_ID + "/twin";
  T_STATUS = String("uavtwin/") + ASSET_ID + "/status";

  if (!ledcAttach(PIN_ESC, LEDC_FREQ, LEDC_RES)) Serial.println("ESC PWM attach FAILED");   // core 3.x API
  escWriteUs(ESC_STOP_US);                      // ESC arming signal: below minimum throttle
  escUsTarget = ESC_STOP_US;
  xTaskCreatePinnedToCore(escTask, "esc", 2048, nullptr, 1, nullptr, 0);

  pinMode(PIN_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), onMarker, FALLING);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  mpuOk = mpuInit();
  if (bme.begin(0x76, &Wire) || bme.begin(0x77, &Wire)) baro = 1;
  else if (bmp.begin(0x76) || bmp.begin(0x77)) baro = 2;
  bmeOk = baro != 0;
#if USE_HX711
  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  hxOk = scale.wait_ready_timeout(500);
  if (hxOk) { scale.set_scale(HX_SCALE); scale.tare(20); }
#endif
  Serial.printf("MPU %d  BME %d  HX711 %d\n", mpuOk, bmeOk, hxOk);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                        // modem sleep makes every MQTT publish block ~100 ms
  wifiScan();

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(768);
}

void loop() {
  static uint32_t lastPub = 0, lastCtl = 0, lastConn = 0;
  uint32_t now = millis();

  uint32_t t0 = micros();
  if (loopEndUs) tGap = max(tGap, t0 - loopEndUs);
  if (now - lastConn > 1000) { lastConn = now; ensureConnected(); }
  static uint32_t lastMpuTry = 0;                // MPU missing at boot (loose wire): keep retrying
  if (!mpuOk && now - lastMpuTry > 2000) { lastMpuTry = now; mpuOk = mpuInit(); if (mpuOk) Serial.println("MPU found"); }
  tConn = max(tConn, micros() - t0); t0 = micros();
  mqtt.loop();
  tMqtt = max(tMqtt, micros() - t0);
#if USE_HX711
  if (tareReq) {                                                  // only with the motor stopped
    tareReq = false;
    if (hxOk && !armed && uApplied < 0.02f) { scale.tare(10); tareCount++; hxLast = NAN; }
  }
  if (hxOk && scale.is_ready()) { hxLast = HX_SIGN * scale.get_units(1); hxLastMs = millis(); }
#endif
  t0 = micros();
  if (mpuOk) mpuSample();                       // ~1 kHz in the idle loop
  tMpu = max(tMpu, micros() - t0);
  loopN++;

  // ---- control at 100 Hz: limit, heartbeat failsafe, slew
  t0 = micros();
  if (now - lastCtl >= 10) {
    float dt = (now - lastCtl) / 1000.0f; lastCtl = now;
    // signed: a /twin message handled in mqtt.loop() above is stamped after `now`, so the
    // difference can be -1 or -2 ms; unsigned it wrapped to ~4e9 and disarmed the motor (30 Nov)
    bool twinAlive = (int32_t)(now - lastTwinMs) < 1000 && mqtt.connected();
    float target = (armed && twinAlive) ? fminf(fminf(uCmd, uLimit), U_HARD_MAX) : 0.0f;
    if (!twinAlive && armed) { armed = false; uCmd = 0; }         // failsafe disarms
    float step = SLEW_PER_S * dt;
    uApplied += constrain(target - uApplied, -10.0f * step, step); // fast down, slow up
    escUsTarget = uApplied < 0.005f ? ESC_STOP_US : ESC_MIN_US + (int)(uApplied * (ESC_MAX_US - ESC_MIN_US));
  }
  tCtl = max(tCtl, micros() - t0);

  // ---- telemetry at 20 Hz
  if (now - lastPub >= 50) {
    lastPub = now;
    uint32_t tp0 = micros();
    if (mpuOk) mpuKeepRange();
    JsonDocument d;
    d["asset"] = ASSET_ID;
    d["seq"] = seq++;
    d["t_ms"] = now;
    d["u"] = uApplied;
    d["u_cmd"] = uCmd;
    d["u_limit"] = uLimit;
    d["armed"] = armed;
    d["rpm"] = rpmNow();
    d["vb"] = analogReadMilliVolts(PIN_VBAT) / 1000.0f * VBAT_SCALE;
    if (vN > 5) {
      double m = vSum / vN, var = vSum2 / vN - m * m;
      d["vib"] = sqrt(var > 0 ? var : 0);                         // m/s^2 rms (AC)
    } else d["vib"] = nullptr;
    vSum = vSum2 = 0; vN = 0;
    if (bmeOk) {
      float T, p, h = NAN;
      if (baro == 1) { T = bme.readTemperature(); p = bme.readPressure(); h = bme.readHumidity(); }
      else           { T = bmp.readTemperature(); p = bmp.readPressure(); }
      // moist-air density with humidity (Tetens), dry air without (BMP280)
      float pv = isnan(h) ? 0.0f : h / 100.0f * 610.78f * expf(17.27f * T / (T + 237.3f));
      float rho = (p - pv) / (287.058f * (T + 273.15f)) + pv / (461.495f * (T + 273.15f));
      // plausibility: a dropped I2C read returns all-ones bytes (~180 C, ~4.5 kPa)
      if (T > -20 && T < 70 && p > 80000 && p < 110000) {
        d["temp_c"] = T; d["press_pa"] = p; d["rho"] = rho;
        if (isnan(h)) d["hum"] = nullptr; else d["hum"] = h;
      } else d["rho"] = nullptr;                                  // twin falls back to its last/nominal value
    } else d["rho"] = nullptr;
#if USE_HX711
    if (hxOk && !isnan(hxLast) && (int32_t)(now - hxLastMs) < 500) d["T_g"] = hxLast; else d["T_g"] = nullptr;
    d["tare_n"] = tareCount;
#else
    d["T_g"] = nullptr;
#endif
    d["twin"] = twinStatus;
    d["loop_hz"] = loopN * 20; loopN = 0;
    d["mpu_fail"] = mpuFail;
    d["us_ctl"] = tCtl; d["us_pub"] = tPub;
    d["twin_age_ms"] = (int32_t)(now - lastTwinMs); d["twin_rx"] = twinRx;                     // loop timing diagnostics (max us)
    tConn = tMqtt = tMpu = tCtl = tGap = 0;
    char buf[512];
    size_t n = serializeJson(d, buf);
    mqtt.publish(T_TEL.c_str(), (const uint8_t*)buf, n, false);
    tPub = micros() - tp0;
  }
  loopEndUs = micros();
}
