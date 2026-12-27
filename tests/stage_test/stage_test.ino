// ===== STAGE TEST - Smart Classroom Monitor (MTE 293) =====
// One sketch for every build stage. Serial Monitor 9600 baud, type a command + Enter.
//
// PROBE: one jumper wire from Arduino D12. Push its free end into a FREE hole
// in the column the menu shows (same half: rows a-e or f-j). The Arduino then
// sets the flags D3-D7 in all 32 combinations and checks that signal.
// D12 is only an INPUT, it cannot damage anything.
//
// Standard state for the logic tests:
//   no flame at the sensor, class switch ON, magnets AT the reed switches,
//   MQ-2 in clean air (its DO LED off). USB + adapter plugged in.
// Needs "DHT sensor library" (Adafruit).

#include <DHT.h>
#include <avr/pgmspace.h>

const uint8_t PIN_FLAME = 2, PIN_HUM_LOW = 3, PIN_TEMP_HIGH = 4, PIN_HUM_HIGH = 5,
              PIN_GAS_MCU = 6, PIN_AIR_BAD = 7, PIN_DHT = 8, PIN_PROBE = 12;
const uint8_t PIN_MQ2 = A0, PIN_MQ135 = A1, PIN_FAN_OUT = A2, PIN_EVAC = A3;
const uint8_t FLAG_PINS[5] = {PIN_HUM_LOW, PIN_TEMP_HIGH, PIN_HUM_HIGH, PIN_GAS_MCU, PIN_AIR_BAD};
// mask bits: 0 HUM_LOW, 1 TEMP_HIGH, 2 HUM_HIGH, 3 GAS_MCU, 4 AIR_BAD

struct Net { char name[13]; char where[18]; char hole[20]; char kind; };
const Net NETS[] PROGMEM = {
  {"TEMP_HIGH", "U2 74HC32 pin 1", "column 11, rows a-e", 'f'},
  {"HUM_HIGH", "U2 74HC32 pin 2", "column 12, rows a-e", 'f'},
  {"GAS_MCU", "U2 74HC32 pin 5", "column 15, rows a-e", 'f'},
  {"AIR_BAD", "U2 74HC32 pin 10", "column 15, rows f-j", 'f'},
  {"HUM_LOW", "U5 CD4081 pin 1", "column 38, rows a-e", 'f'},
  {"W", "U1 74HC04 pin 1", "column 2, rows a-e", 'x'},
  {"P", "U4 74HC08 pin 5", "column 33, rows a-e", 'x'},
  {"MQ2_DO", "U1 74HC04 pin 11", "column 5, rows f-j", 'x'},
  {"FLAME_DO", "U1 74HC04 pin 13", "column 3, rows f-j", 'x'},
  {"nW", "U1 74HC04 pin 2", "column 3, rows a-e", 'g'},
  {"nFAN", "U1 74HC04 pin 4", "column 5, rows a-e", 'g'},
  {"nDANGER", "U1 74HC04 pin 6", "column 7, rows a-e", 'g'},
  {"GAS_HW", "U1 74HC04 pin 10", "column 6, rows f-j", 'g'},
  {"FIRE", "U1 74HC04 pin 12", "column 4, rows f-j", 'g'},
  {"COMFORT_BAD", "U2 74HC32 pin 3", "column 13, rows a-e", 'g'},
  {"GAS", "U2 74HC32 pin 6", "column 16, rows a-e", 'g'},
  {"DANGER", "U2 74HC32 pin 8", "column 17, rows f-j", 'g'},
  {"FAN", "U2 74HC32 pin 11", "column 14, rows f-j", 'g'},
  {"DANGER2", "U3 74HC32 pin 3", "column 22, rows a-e", 'g'},
  {"MIST_OUT", "U3 74HC32 pin 6", "column 25, rows a-e", 'g'},
  {"OPEN_WINDOW", "U4 74HC08 pin 3", "column 31, rows a-e", 'g'},
  {"EVACUATE", "U4 74HC08 pin 6", "column 34, rows a-e", 'g'},
  {"FAN_OUT", "U4 74HC08 pin 8", "column 35, rows f-j", 'g'},
  {"AIR_OK", "U4 74HC08 pin 11", "column 32, rows f-j", 'g'},
  {"M1", "U5 CD4081 pin 3", "column 40, rows a-e", 'g'},
  {"MIST", "U5 CD4081 pin 4", "column 41, rows a-e", 'g'},
  {"SENSOR_FAULT", "U6 CD4070 pin 3", "column 49, rows a-e", 'g'},
  {"SENSORS_OK", "U7 CD4077 pin 3", "column 58, rows a-e", 'g'},
};
const uint8_t N_NETS = sizeof(NETS) / sizeof(NETS[0]);

DHT dht(PIN_DHT, DHT22);

void setFlags(uint8_t m) { for (uint8_t i = 0; i < 5; i++) digitalWrite(FLAG_PINS[i], (m >> i) & 1); delay(15); }
void line() { Serial.println(F("------------------------------------------------")); }

void waitEnter() {
  Serial.println(F("   >> type n and press Enter"));
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {}
  delay(50); while (Serial.available()) Serial.read();
}

// expected value of net i, given flags m and the external inputs
uint8_t expected(uint8_t i, uint8_t m, uint8_t W, uint8_t P, uint8_t MQ, uint8_t FL) {
  uint8_t HL = m & 1, TH = (m >> 1) & 1, HH = (m >> 2) & 1, GM = (m >> 3) & 1, AB = (m >> 4) & 1;
  uint8_t GAS_HW = !MQ, FIRE = !FL, nW = !W;
  uint8_t COMFORT = TH | HH, GAS = GAS_HW | GM, DANGER = GAS | AB, FAN = COMFORT | DANGER;
  uint8_t DANGER2 = DANGER | FIRE, M1 = HL & nW, MIST = M1 & !DANGER;
  uint8_t SF = GAS_HW ^ GM;
  switch (i) {
    case 0: return TH;  case 1: return HH;  case 2: return GM;  case 3: return AB;  case 4: return HL;
    case 5: return W;   case 6: return P;   case 7: return MQ;  case 8: return FL;
    case 9: return nW;  case 10: return !FAN; case 11: return !DANGER; case 12: return GAS_HW; case 13: return FIRE;
    case 14: return COMFORT; case 15: return GAS; case 16: return DANGER; case 17: return FAN;
    case 18: return DANGER2; case 19: return MIST | FIRE;
    case 20: return COMFORT & nW; case 21: return DANGER2 & P; case 22: return FAN & FL; case 23: return (!FAN) & FL;
    case 24: return M1; case 25: return MIST; case 26: return SF; case 27: return !SF;
  }
  return 0;
}

void printFlags(uint8_t m) {
  Serial.print(F("HL=")); Serial.print(m & 1); Serial.print(F(" TH=")); Serial.print((m >> 1) & 1);
  Serial.print(F(" HH=")); Serial.print((m >> 2) & 1); Serial.print(F(" GAS=")); Serial.print((m >> 3) & 1);
  Serial.print(F(" AIR=")); Serial.print((m >> 4) & 1);
}

void showWhere(const Net &n) {
  Serial.print(F("   Put the PROBE (wire from D12) into: ")); Serial.print(n.where);
  Serial.print(F("  ->  ")); Serial.println(n.hole);
}

uint8_t readProbe() { delay(5); return digitalRead(PIN_PROBE); }

void testNet(uint8_t i) {
  Net n; memcpy_P(&n, &NETS[i], sizeof(Net));
  line(); Serial.print(F("NET ")); Serial.print(i + 1); Serial.print(F(": ")); Serial.println(n.name);
  showWhere(n);
  waitEnter();

  if (n.kind == 'x') {   // external inputs: ask the user to change them
    uint8_t a = 0, b = 0, ea = 0, eb = 0;
    if (i == 5)      { Serial.println(F("   Magnets AT the reed switches (window + door closed).")); waitEnter(); a = readProbe(); ea = 0;
                       Serial.println(F("   Move ONE magnet away (window or door open).")); waitEnter(); b = readProbe(); eb = 1; }
    else if (i == 6) { Serial.println(F("   Class switch ON.")); waitEnter(); a = readProbe(); ea = 1;
                       Serial.println(F("   Class switch OFF.")); waitEnter(); b = readProbe(); eb = 0; }
    else if (i == 7) { Serial.println(F("   MQ-2 in clean air (module DO LED off).")); waitEnter(); a = readProbe(); ea = 1;
                       Serial.println(F("   Hold UNLIT lighter gas at the MQ-2 for 3 s (DO LED on).")); waitEnter(); b = readProbe(); eb = 0; }
    else             { Serial.println(F("   No flame near the flame sensor.")); waitEnter(); a = readProbe(); ea = 1;
                       Serial.println(F("   Hold a lighter flame 10-20 cm in front of it.")); waitEnter(); b = readProbe(); eb = 0; }
    Serial.print(F("   step 1: ")); Serial.print(a); Serial.print(F(" (expected ")); Serial.print(ea); Serial.println(a == ea ? F(")  PASS") : F(")  FAIL <---"));
    Serial.print(F("   step 2: ")); Serial.print(b); Serial.print(F(" (expected ")); Serial.print(eb); Serial.println(b == eb ? F(")  PASS") : F(")  FAIL <---"));
    return;
  }

  // flags and gate outputs: standard state, all 32 flag combinations
  uint8_t FL = digitalRead(PIN_FLAME);
  if (!FL) Serial.println(F("   WARNING: flame sensor sees a flame. Remove it for the standard state."));
  uint8_t errors = 0, shown = 0, seen0 = 0, seen1 = 0;
  for (uint8_t m = 0; m < 32; m++) {
    setFlags(m);
    uint8_t got = readProbe(), exp = expected(i, m, 0, 1, 1, FL);
    if (got) seen1 = 1; else seen0 = 1;
    if (got != exp) {
      errors++;
      if (shown < 4) { Serial.print(F("   mismatch: ")); printFlags(m); Serial.print(F("  got ")); Serial.print(got);
                       Serial.print(F(" expected ")); Serial.println(exp); shown++; }
    }
  }
  setFlags(0);
  if (errors == 0) { Serial.print(F("   PASS - all 32 combinations correct for ")); Serial.println(n.name); }
  else {
    Serial.print(F("   FAIL <--- ")); Serial.print(errors); Serial.println(F(" of 32 wrong"));
    if (!seen0) Serial.println(F("   Probe always 1: wire stuck to +5V, or the gate's input is floating/wrong."));
    if (!seen1) Serial.println(F("   Probe always 0: probe in wrong hole, chip has no power (pin 14/7), or input wire missing."));
    Serial.println(F("   Is the standard state right? (class switch ON, magnets at reeds, MQ-2 DO LED off)"));
  }
}

void testSensors() {
  line(); Serial.println(F("SENSORS"));
  float t = NAN, h = NAN;
  for (uint8_t k = 0; k < 3 && (isnan(t) || isnan(h)); k++) { delay(2100); t = dht.readTemperature(); h = dht.readHumidity(); }
  if (isnan(t)) Serial.println(F("   DHT22: FAIL <--- no data (wires 57-59: + LOGIC 5V, - GND, OUT D8)"));
  else { Serial.print(F("   DHT22: ")); Serial.print(t, 1); Serial.print(F(" C, ")); Serial.print(h, 0); Serial.println(F(" %  PASS")); }
  int a0 = analogRead(PIN_MQ2), a1 = analogRead(PIN_MQ135);
  Serial.print(F("   MQ-2 A0 = ")); Serial.print(a0);    Serial.println(a0 > 5 && a0 < 1015 ? F("  PASS") : F("  FAIL <--- check AO wire + adapter"));
  Serial.print(F("   MQ-135 A1 = ")); Serial.print(a1);  Serial.println(a1 > 5 && a1 < 1015 ? F("  PASS") : F("  FAIL <--- check AO wire + adapter"));
  Serial.print(F("   Flame D2 = ")); Serial.print(digitalRead(PIN_FLAME)); Serial.println(F("  (1 = no flame)"));
}

void testDrivers() {
  line(); Serial.println(F("DRIVERS (fan, mist, buzzer) - 4 s each. Magnets at reeds, class switch ON."));
  setFlags(2);  delay(200); Serial.print(F("   FAN   : FAN_OUT(A2)=")); Serial.print(digitalRead(PIN_FAN_OUT)); Serial.println(F("  -> fan spins")); delay(4000);
  setFlags(1);  delay(200); Serial.println(F("   MIST  : HUM_LOW=1 -> mist module sprays")); delay(4000);
  setFlags(16); delay(200); Serial.print(F("   BUZZER: AIR_BAD=1 -> buzzer beeps + fan, EVACUATE(A3)=")); Serial.println(digitalRead(PIN_EVAC)); digitalWrite(13, LOW); delay(4000); digitalWrite(13, HIGH);
  setFlags(0);  Serial.println(F("   all off"));
}

void printMenu() {
  line();
  Serial.println(F("STAGE TEST - type a number or letter + Enter"));
  for (uint8_t i = 0; i < N_NETS; i++) {
    Net n; memcpy_P(&n, &NETS[i], sizeof(Net));
    if (i == 0) Serial.println(F(" Arduino flags at the gates (stage E):"));
    if (i == 5) Serial.println(F(" Switches and sensor outputs at the gates (stage D):"));
    if (i == 9) Serial.println(F(" Gate outputs (stage F):"));
    Serial.print(F("  ")); if (i + 1 < 10) Serial.print(' '); Serial.print(i + 1); Serial.print(F("  ")); Serial.println(n.name);
  }
  Serial.println(F("   s  sensors    d  drivers (fan, mist, buzzer)    m  menu"));
  line();
}

void setup() {
  Serial.begin(9600);
  for (uint8_t i = 0; i < 5; i++) { pinMode(FLAG_PINS[i], OUTPUT); digitalWrite(FLAG_PINS[i], LOW); }
  pinMode(PIN_FLAME, INPUT); pinMode(PIN_PROBE, INPUT); pinMode(PIN_FAN_OUT, INPUT); pinMode(PIN_EVAC, INPUT);
  digitalWrite(13, HIGH); pinMode(13, OUTPUT);   // buzzer - leg on D13: HIGH = quiet
  dht.begin();
  delay(300);
  Serial.println(F("\nSMART CLASSROOM MONITOR - STAGE TEST"));
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  delay(60);
  char buf[6]; uint8_t k = 0;
  while (Serial.available() && k < 5) { char c = Serial.read(); if (c != '\r' && c != '\n' && c != ' ') buf[k++] = c; }
  while (Serial.available()) Serial.read();
  buf[k] = 0;
  if (k == 0) return;
  if (buf[0] == 's' || buf[0] == 'S') testSensors();
  else if (buf[0] == 'd' || buf[0] == 'D') testDrivers();
  else if (buf[0] == 'm' || buf[0] == 'M') { printMenu(); return; }
  else { int v = atoi(buf); if (v >= 1 && v <= N_NETS) testNet(v - 1); else Serial.println(F("Unknown command.")); }
  Serial.println(F("(type m for the menu)"));
}
