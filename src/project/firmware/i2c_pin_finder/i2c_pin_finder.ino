/*
  i2c_pin_finder.ino - find which ESP32 pins an I2C sensor is really wired to.
  Tries every SDA/SCL pair among the usable GPIOs and reports where 0x68
  (MPU6050) or 0x76/0x77 (BME280) answers. Serial Monitor 115200.
  Afterwards re-flash sensor_check.ino.
*/
#include <Wire.h>

const int pins[] = {4, 5, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 32, 33};
const int N = sizeof(pins) / sizeof(pins[0]);
const uint8_t addrs[] = {0x68, 0x69, 0x76, 0x77};

void setup() {
  Serial.begin(115200); delay(500);
  Serial.println("\n=== I2C pin finder ===");
  int hits = 0;
  for (int i = 0; i < N; i++) {
    for (int j = 0; j < N; j++) {
      if (i == j) continue;
      Wire.begin(pins[i], pins[j], 100000);
      Wire.setTimeOut(20);
      for (uint8_t a : addrs) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
          Serial.printf("FOUND 0x%02X  SDA=GPIO%d  SCL=GPIO%d\n", a, pins[i], pins[j]);
          hits++;
        }
      }
      Wire.end();
    }
  }
  Serial.printf("scan done, %d hit(s)\n", hits);
}

void loop() {}
