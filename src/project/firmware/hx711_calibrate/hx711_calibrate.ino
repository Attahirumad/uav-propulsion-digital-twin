/*
  hx711_calibrate.ino  -  Twin Rig V2, load-cell mode
  Finds HX_SCALE (counts per gram) for esp32_twin_rig.ino.

  Wiring: HX711 VCC->3V3, GND->GND, DT->GPIO16, SCK->GPIO17
  Library: "HX711" by Bogdan Necula (bogde)
  Serial Monitor: 115200 baud, line ending "Newline"

  Commands:
    t        tare (zero) with nothing pushing on the motor
    c200     you have applied 200 g in the thrust direction -> prints HX_SCALE
    r        print the raw reading (counts) once
  Readings in grams print every 0.5 s once a scale is set.
*/
#include <HX711.h>

const int PIN_HX_DT = 16, PIN_HX_SCK = 17;
HX711 scale;
float hxScale = 0.0f;   // counts per gram, 0 = not calibrated yet

void setup() {
  Serial.begin(115200);
  delay(300);
  scale.begin(PIN_HX_DT, PIN_HX_SCK);
  if (!scale.wait_ready_timeout(1000)) {
    Serial.println("HX711 NOT FOUND: check VCC/GND, DT on GPIO16, SCK on GPIO17");
  } else {
    scale.tare(20);
    Serial.println("HX711 OK. Tared. Apply a known mass and type c<grams>, e.g. c200");
  }
}

void loop() {
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s == "t") {
      scale.tare(20);
      Serial.println("tared");
    } else if (s == "r") {
      Serial.printf("raw (counts above tare): %.0f\n", scale.get_value(20));
    } else if (s.startsWith("c")) {
      float grams = s.substring(1).toFloat();
      if (grams <= 0) { Serial.println("type c followed by the mass in grams, e.g. c200"); return; }
      float counts = scale.get_value(30);
      hxScale = counts / grams;
      scale.set_scale(hxScale);
      Serial.printf("counts %.0f for %.1f g  ->  HX_SCALE = %.3f\n", counts, grams, hxScale);
      Serial.println("Copy that number into esp32_twin_rig.ino:  const float HX_SCALE = ...;");
      if (hxScale < 0) Serial.println("Negative: swap the A- and A+ wires (or keep the negative number).");
    }
  }
  static uint32_t t0 = 0;
  if (hxScale != 0.0f && millis() - t0 > 500 && scale.is_ready()) {
    t0 = millis();
    Serial.printf("thrust: %.1f g\n", scale.get_units(5));
  }
}
