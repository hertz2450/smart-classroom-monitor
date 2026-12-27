// ===== DHT22 TEST - Smart Classroom Monitor (MTE 293) =====
// Prints temperature and humidity every 1 second.
// Wiring: DHT22 + -> top + rail (wire 57), - -> top - rail (wire 58), OUT -> D8 (wire 59)
// Serial Monitor: 9600 baud. Needs "DHT sensor library" (Adafruit).
// Note: the DHT22 itself only measures every 2 s, so some values repeat.

#include <DHT.h>

const uint8_t PIN_DHT = 8;
DHT dht(PIN_DHT, DHT22);

unsigned long n = 0;

void setup() {
  Serial.begin(9600);
  dht.begin();
  Serial.println(F("\nDHT22 TEST - 1 reading per second"));
  Serial.println(F("Waiting 2 s for the sensor to start..."));
  delay(2000);
}

void loop() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  n++;

  Serial.print(n);
  Serial.print(F(")  "));
  if (isnan(t) || isnan(h)) {
    Serial.println(F("NO DATA  <-- check: + to 5V, - to GND, OUT to D8"));
  } else {
    Serial.print(F("T = "));
    Serial.print(t, 1);
    Serial.print(F(" C    H = "));
    Serial.print(h, 0);
    Serial.println(F(" %"));
  }
  delay(1000);
}
