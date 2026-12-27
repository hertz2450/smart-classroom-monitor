// ===== LED TEST - Smart Classroom Monitor (MTE 293) =====
// The LEDs are driven by the logic gates, not by the Arduino.
// Some LEDs are opposites (AIR OK vs FAN, SENSORS OK vs SENSOR FAULT),
// so they can never be on together. This sketch switches between 2 states
// every 3 seconds. Together the 2 states light 8 of the 9 LEDs.
// The FIRE LED needs a real flame at the flame sensor.
//
// Before starting: USB + adapter plugged in, class switch ON,
// magnets next to the window and door reed switches (window closed).
// Serial Monitor 9600 baud shows which LEDs should be on.

const uint8_t PIN_FLAME     = 2;
const uint8_t PIN_HUM_LOW   = 3;
const uint8_t PIN_TEMP_HIGH = 4;
const uint8_t PIN_HUM_HIGH  = 5;
const uint8_t PIN_GAS_MCU   = 6;
const uint8_t PIN_AIR_BAD   = 7;

void setup() {
  Serial.begin(9600);
  uint8_t outs[] = {PIN_HUM_LOW, PIN_TEMP_HIGH, PIN_HUM_HIGH, PIN_GAS_MCU, PIN_AIR_BAD};
  for (uint8_t i = 0; i < 5; i++) { pinMode(outs[i], OUTPUT); digitalWrite(outs[i], LOW); }
  pinMode(PIN_FLAME, INPUT);
  Serial.println(F("LED TEST - 2 states, 3 s each"));
}

void loop() {
  // State A: hot room + gas
  digitalWrite(PIN_HUM_LOW, LOW);
  digitalWrite(PIN_TEMP_HIGH, HIGH);
  digitalWrite(PIN_GAS_MCU, HIGH);
  Serial.println(F("A: ON = FAN, WINDOW, DANGER, EVACUATE, SENSOR FAULT (+ fan spins)"));
  if (digitalRead(PIN_FLAME) == 0) Serial.println(F("   flame seen: FIRE + MIST on, FAN off"));
  delay(3000);

  // State B: normal + dry air
  digitalWrite(PIN_TEMP_HIGH, LOW);
  digitalWrite(PIN_GAS_MCU, LOW);
  digitalWrite(PIN_HUM_LOW, HIGH);
  Serial.println(F("B: ON = AIR OK, MIST, SENSORS OK"));
  if (digitalRead(PIN_FLAME) == 0) Serial.println(F("   flame seen: FIRE + MIST on, FAN off"));
  delay(3000);
}
