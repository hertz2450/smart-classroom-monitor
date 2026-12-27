// ===== PROBE LIVE - Smart Classroom Monitor (MTE 293) =====
// Very simple tester. No menu, no typing.
// A jumper from Arduino D12 is the PROBE. Touch any breadboard hole with
// its free end and the Serial Monitor shows the value 2 times per second:
//   1 = HIGH (about 5 V)     0 = LOW (0 V)
// Serial Monitor: 9600 baud.

const uint8_t PROBE = 12;
const uint8_t FLAGS[] = {3, 4, 5, 6, 7};   // Arduino -> chips flags, kept LOW (all OK)

void setup() {
  Serial.begin(9600);
  pinMode(PROBE, INPUT);
  for (uint8_t i = 0; i < 5; i++) { pinMode(FLAGS[i], OUTPUT); digitalWrite(FLAGS[i], LOW); }

  Serial.println();
  Serial.println(F("=========== PROBE LIVE ==========="));
  Serial.println(F("Probe = wire from D12."));
  Serial.println(F("Put its free end in a hole."));
  Serial.println(F("1 = 5V    0 = 0V"));
  Serial.println();
  Serial.println(F("STEP 8 CHECKS (T1-T3 plugged in):"));
  Serial.println(F(" Col 33 (a-e)  switch ON -> 1, OFF -> 0"));
  Serial.println(F(" Col 3  (a-e)  nW      -> 1"));
  Serial.println(F(" Col 6  (f-j)  GAS_HW  -> 0"));
  Serial.println(F(" Col 4  (f-j)  FIRE    -> 0"));
  Serial.println(F("=================================="));
  Serial.println();
}

void loop() {
  int v = digitalRead(PROBE);
  Serial.print(F("PROBE = "));
  Serial.print(v);
  Serial.println(v ? F("   (HIGH, 5V)") : F("   (LOW, 0V)"));
  delay(500);
}
