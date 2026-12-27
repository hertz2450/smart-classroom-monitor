/*
  MTE 293 - Smart Classroom Air-Quality & Safety Monitor
  Microcontroller part (Arduino Uno, 5 V)

  Behaviour:
    - During the 30 s sensor warm-up the servos CLOSE the window and the door
      and ignore the gates. After the warm-up they follow FAN_OUT / EVACUATE.
    - Class switch (P) is shown on the LCD and in the Serial Monitor.
      Wire: breadboard column 33 (U4 pin 5) -> Arduino D11.
    - A servo is switched off 0.8 s after it reaches its position, so it does not keep pushing.
      Servo angles measured with servo_cal: window 25 / 180, door 80 / 180.
    - BUZZER driven directly by the Arduino (no transistor):
        DANGER2 (U3 pin 3, column 22) -> wire -> D12   (Arduino reads the gate output)
        Buzzer + (long leg) -> Arduino 5V,  buzzer - (short leg) -> D13
        D13 LOW = buzzer ON. It sounds on DANGER2 (after the warm-up) and always on FIRE (D2).
    - MQ-2 gas limit is RELATIVE: baseline measured after warm-up + 150.
    - LCD shows ALL values at once with units (no page switching).
      Gas and air quality are shown as ESTIMATED ppm (datasheet curves).

  Role:
    - Reads the DHT22, MQ-2 (AO) and MQ-135 (AO) sensors
    - Compares the readings with thresholds (with hysteresis)
    - Sends 1-bit flags to the 74HC / CD4000 logic gates
    - Prints the values to the Serial Monitor and (optional) the I2C LCD
    - Moves the window / door servos from the gate outputs FAN_OUT (A2) and EVACUATE (A3)

  All decisions (fan, mist, alarm, LEDs) are made by the HARDWARE GATES.
  This code only converts sensor readings into flags.

  Pin map:
    DHT22 data  -> D8   (pull-up is on the DHT22 module)
    MQ-2 AO     -> A0
    MQ-135 AO   -> A1   (air quality: CO2, alcohol, smoke ...)
    HUM_LOW     -> D3   -> U5 CD4081 pin 1
    TEMP_HIGH   -> D4   -> 74HC32 gate 1 input (pin 1)
    HUM_HIGH    -> D5   -> 74HC32 gate 1 input (pin 2)
    GAS_MCU     -> D6   -> 74HC32 pin 5, CD4070 pin 2, CD4077 pin 2
    AIR_BAD     -> D7   -> 74HC32 gate 3 input (pin 10)
    Flame sensor DO -> 74HC04 gate 6 (FIRE) and also Arduino D2 (LCD message only).
  MQ-2 DO is active-LOW (LOW = gas): it goes through 74HC04 gate 5 to make GAS_HW,
    then to the gates (not to the Arduino).
  Wokwi: set the MQ-2 "threshold" to 2.0 V so DO matches GAS_ON (ADC 400).

  Libraries: "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor",
             "LiquidCrystal I2C" (only if USE_LCD = 1), "Servo"

  Simulation tip (Cirkit / Wokwi): replace MQ-2 AO and MQ-135 AO with potentiometers on A0 / A1.
*/

#include <DHT.h>
#include <Servo.h>

#define USE_LCD 1          // 0 = no LCD, only Serial
#define SIMULATION 0       // 1 = Wokwi (short warm-up), 0 = real hardware
#if USE_LCD
  #include <Wire.h>
  #include <LiquidCrystal_I2C.h>
  LiquidCrystal_I2C lcd(0x27, 16, 2);   // try 0x3F if the screen stays blank
#endif

// ---------- Pins ----------
const uint8_t DHT_PIN       = 8;
const uint8_t MQ2_AO_PIN    = A0;
const uint8_t AQ_AO_PIN     = A1;   // MQ-135
// servos (window = D9, door = D10) are commanded by the gate outputs FAN_OUT (A2) and EVACUATE (A3)
const uint8_t PIN_SERVO_WIN  = 9;
const uint8_t PIN_SERVO_DOOR = 10;
const uint8_t PIN_FAN_OUT    = A2;   // from U4 74HC08 pin 8
const uint8_t PIN_EVACUATE   = A3;   // from U4 74HC08 pin 6
// calibrate these 4 angles on the real model (depends on how the horn is mounted)
// Servo angles. If a servo still hums / pushes when closed, move its CLOSED value
// 5 degrees toward OPEN (e.g. 170 -> 165) and upload again.
const int WIN_CLOSED = 25,  WIN_OPEN = 180;   // measured with servo_cal (12 Dec)
const int DOOR_CLOSED = 80, DOOR_OPEN = 180;  // measured with servo_cal (12 Dec), closed 10 deg further
Servo servoWin, servoDoor;
int angWin = WIN_CLOSED, angDoor = DOOR_CLOSED;
unsigned long lastServo = 0;
unsigned long winStill = 0, doorStill = 0;   // time the servo reached its target
const unsigned long SERVO_REST_MS = 800UL;   // then the signal is switched off: no pushing / humming
const uint8_t PIN_FLAME_DO  = 2;   // flame sensor DO (active-LOW), read only for the LCD message
const uint8_t PIN_HUM_LOW   = 3;
const uint8_t PIN_TEMP_HIGH = 4;
const uint8_t PIN_HUM_HIGH  = 5;
const uint8_t PIN_GAS_MCU   = 6;
const uint8_t PIN_AIR_BAD   = 7;
const uint8_t PIN_DANGER2   = 12;  // DANGER2 (column 22, U3 pin 3) -> D12
const uint8_t PIN_BUZZER    = 13;  // buzzer - leg (buzzer + on 5 V). LOW = buzzer ON
const uint8_t PIN_CLASS_SW  = 11;  // class switch net (column 33) -> D11. 1 = class in session

DHT dht(DHT_PIN, DHT22);

// ---------- Thresholds (ON / OFF = hysteresis) ----------
// Change these values after calibration
const float TEMP_HIGH_ON  = 35.0, TEMP_HIGH_OFF = 33.0;   // degC (fan on at 35, off below 33 - 14 Dec)
const float HUM_HIGH_ON   = 70.0, HUM_HIGH_OFF  = 65.0;   // %RH
const float HUM_LOW_ON    = 25.0, HUM_LOW_OFF   = 30.0;   // %RH (lowered 14 Dec: room is ~32%)
const int   GAS_DELTA_ON  = 150,  GAS_DELTA_OFF = 100;    // MQ-2: ADC counts above its clean-air baseline
// MQ-135: baseline is measured in clean air after warm-up; AIR_BAD = reading rises above baseline
const int   AQ_DELTA_ON   = 150,  AQ_DELTA_OFF  = 100;    // ADC counts above baseline

#if SIMULATION
const unsigned long MQ2_WARMUP_MS = 3000UL;   // short warm-up in simulation
#else
const unsigned long MQ2_WARMUP_MS = 30000UL;  // MQ-2 heater warm-up (longer is better)
#endif
const unsigned long DHT_PERIOD_MS = 2000UL;   // DHT22 can be read every 2 s

// ---------- State ----------
bool tempHigh = false, humHigh = false, humLow = false, gasMcu = false, airBad = false;
float temperature = NAN, humidity = NAN;
int gasRaw = 0, aqRaw = 0, aqBase = -1, gasBase = -1;   // aqBase = -1 until calibrated
unsigned long lastDht = 0, lastPrint = 0;
bool warmMsg = false;       // 'warm-up done' message printed once
uint8_t lcdPage = 0;

// Hysteresis helper: above=true -> flag turns on when value >= on, off when value <= off
//                    above=false -> flag turns on when value <= on, off when value >= off
bool hyst(bool state, float v, float on, float off, bool above) {
  if (above) {
    if (!state && v >= on)  return true;
    if (state  && v <= off) return false;
  } else {
    if (!state && v <= on)  return true;
    if (state  && v >= off) return false;
  }
  return state;
}

float readAvgVolt(uint8_t pin, int n) {
  long sum = 0;
  for (int i = 0; i < n; i++) { sum += analogRead(pin); delay(5); }
  return (sum / (float)n) * 5.0 / 1023.0;
}

void writeFlags() {
  digitalWrite(PIN_TEMP_HIGH, tempHigh);
  digitalWrite(PIN_HUM_HIGH,  humHigh);
  digitalWrite(PIN_HUM_LOW,   humLow);
  digitalWrite(PIN_GAS_MCU,   gasMcu);
  digitalWrite(PIN_AIR_BAD,   airBad);
}

// ---- ppm estimate for the LCD only (14 Dec) ----------------------------------
// The gates and thresholds still use the raw ADC values. For the display we
// convert to an ESTIMATED ppm with the datasheet curves. The reading taken after
// warm-up is treated as clean air (Rs/R0 = 9.83 for MQ-2, 3.6 for MQ-135).
float rsRatio(int adc, int base, float cleanRatio) {
  adc  = constrain(adc, 1, 1022);
  base = constrain(base, 1, 1022);
  float rs  = 1023.0 / adc  - 1.0;          // Rs / RL
  float rs0 = 1023.0 / base - 1.0;          // Rs / RL in clean air
  float r = cleanRatio * rs / rs0;           // Rs / R0
  return (r < 0.05) ? 0.05 : r;
}
long lpgPpm(int adc, int base) {             // MQ-2, LPG curve
  return (long)(574.25 * pow(rsRatio(adc, base, 9.83), -2.222) + 0.5);
}
long co2Ppm(int adc, int base) {             // MQ-135, CO2 curve (+400 ppm outdoor air)
  return (long)(400.0 + 110.47 * pow(rsRatio(adc, base, 3.6), -2.862) + 0.5);
}
void fmt3(long v, char *out, size_t n) {     // at most 3 characters: 412, 1k2, 15k
  if (v < 0) v = 0;
  if (v < 1000)       snprintf(out, n, "%ld", v);
  else if (v < 10000) snprintf(out, n, "%ldk%ld", v / 1000, (v % 1000) / 100);
  else if (v < 99000) snprintf(out, n, "%ldk", v / 1000);
  else                snprintf(out, n, "99k");
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_TEMP_HIGH, OUTPUT);
  pinMode(PIN_HUM_HIGH,  OUTPUT);
  pinMode(PIN_HUM_LOW,   OUTPUT);
  pinMode(PIN_GAS_MCU,   OUTPUT);
  pinMode(PIN_AIR_BAD,   OUTPUT);
  pinMode(PIN_FLAME_DO,  INPUT_PULLUP);
  pinMode(PIN_FAN_OUT,   INPUT);
  pinMode(PIN_EVACUATE,  INPUT);
  pinMode(PIN_DANGER2,   INPUT);
  digitalWrite(PIN_BUZZER, HIGH);       // HIGH = quiet
  pinMode(PIN_BUZZER,    OUTPUT);
  pinMode(PIN_CLASS_SW,  INPUT);       // 10k pull-down is on the breadboard (part #80)
  angWin = WIN_CLOSED; angDoor = DOOR_CLOSED;   // start closed
  servoWin.attach(PIN_SERVO_WIN);   servoWin.write(angWin);
  servoDoor.attach(PIN_SERVO_DOOR); servoDoor.write(angDoor);
  writeFlags();                       // all flags 0 at start
  dht.begin();

#if USE_LCD
  lcd.init();
  lcd.backlight();
  lcd.print("Classroom Monitor");
  lcd.setCursor(0, 1);
  lcd.print("Sensors warm-up ");
#endif

  Serial.println(F("MQ-2 / MQ-135 warming up - start the system in clean air"));
}

void loop() {
  unsigned long now = millis();

  // ---- DHT22: temperature & humidity ----
  if (now - lastDht >= DHT_PERIOD_MS) {
    lastDht = now;
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (isnan(t) || isnan(h)) {
      Serial.println(F("DHT22 read error - keeping previous flags"));
    } else {
      temperature = t; humidity = h;
      tempHigh = hyst(tempHigh, t, TEMP_HIGH_ON, TEMP_HIGH_OFF, true);
      humHigh  = hyst(humHigh,  h, HUM_HIGH_ON,  HUM_HIGH_OFF,  true);
      humLow   = hyst(humLow,   h, HUM_LOW_ON,   HUM_LOW_OFF,   false);
    }
  }

  // ---- MQ-2: gas (butane / LPG / smoke) ----
  gasRaw = analogRead(MQ2_AO_PIN);
  bool warmedUp = (now >= MQ2_WARMUP_MS);
  if (warmedUp && gasBase < 0) {                   // one-time MQ-2 baseline in clean air
    gasBase = (int)(readAvgVolt(MQ2_AO_PIN, 50) * 1023.0 / 5.0);
    Serial.print(F("MQ-2 baseline (clean air) = ")); Serial.println(gasBase);
  }
  if (gasBase >= 0) gasMcu = hyst(gasMcu, gasRaw, gasBase + GAS_DELTA_ON, gasBase + GAS_DELTA_OFF, true);
  else          gasMcu = false;   // readings are not valid during warm-up

  // ---- MQ-135: air quality ----
  aqRaw = analogRead(AQ_AO_PIN);
  if (warmedUp && aqBase < 0) {                    // one-time baseline in clean air
    aqBase = (int)(readAvgVolt(AQ_AO_PIN, 50) * 1023.0 / 5.0);
    Serial.print(F("MQ-135 baseline (clean air) = ")); Serial.println(aqBase);
  }
  if (aqBase >= 0) airBad = hyst(airBad, aqRaw, aqBase + AQ_DELTA_ON, aqBase + AQ_DELTA_OFF, true);
  else             airBad = false;

  writeFlags();

  bool fire = (digitalRead(PIN_FLAME_DO) == LOW);   // fan stop / mist / alarm are done by the gates

  bool classOn = digitalRead(PIN_CLASS_SW) == HIGH;
  bool fanOut  = digitalRead(PIN_FAN_OUT)  == HIGH;
  bool evac    = digitalRead(PIN_EVACUATE) == HIGH;
  bool danger2 = digitalRead(PIN_DANGER2)  == HIGH;
  // buzzer = DANGER2 from the gates (LOW turns it on). Quiet during the warm-up.
  // buzzer: DANGER2 from the gates (after warm-up) OR fire seen directly on D2 (always)
  bool alarm = fire || (warmedUp && danger2);
  digitalWrite(PIN_BUZZER, alarm ? LOW : HIGH);   // LOW = ON (buzzer + on 5V, - on D13)

  if (warmedUp && !warmMsg) { warmMsg = true; Serial.println(F("Warm-up done - servos now follow the gates")); }
  // ---- Servos: closed during warm-up, then follow the gates ----
  // move 2 degrees every 15 ms toward the target (smooth, low current peaks)
  if (now - lastServo >= 15UL) {
    lastServo = now;
    int tWin  = (warmedUp && fanOut) ? WIN_OPEN  : WIN_CLOSED;   // ventilate when the fan runs
    int tDoor = (warmedUp && evac)   ? DOOR_OPEN : DOOR_CLOSED;  // open the door to evacuate
    if (angWin != tWin) {
      if (!servoWin.attached()) servoWin.attach(PIN_SERVO_WIN);
      angWin += (tWin > angWin) ? min(2, tWin - angWin) : -min(2, angWin - tWin);
      servoWin.write(angWin); winStill = now;
    } else if (servoWin.attached() && now - winStill > SERVO_REST_MS) servoWin.detach();   // stop pushing
    if (angDoor != tDoor) {
      if (!servoDoor.attached()) servoDoor.attach(PIN_SERVO_DOOR);
      angDoor += (tDoor > angDoor) ? min(2, tDoor - angDoor) : -min(2, angDoor - tDoor);
      servoDoor.write(angDoor); doorStill = now;
    } else if (servoDoor.attached() && now - doorStill > SERVO_REST_MS) servoDoor.detach();
  }

  // ---- Display every second ----
  if (now - lastPrint >= 1000UL) {
    lastPrint = now;
    Serial.print(F("T="));    Serial.print(temperature, 1);
    Serial.print(F("C H="));  Serial.print(humidity, 0);
    Serial.print(F("% GAS=")); Serial.print(gasRaw);
    Serial.print(warmedUp ? F("") : F("(warm-up)"));
    Serial.print(F(" (base ")); Serial.print(gasBase); Serial.print(F(")"));
    Serial.print(F(" AQ="));  Serial.print(aqRaw);
    Serial.print(F(" (base ")); Serial.print(aqBase);
    Serial.print(F(") | flags TH=")); Serial.print(tempHigh);
    Serial.print(F(" HH=")); Serial.print(humHigh);
    Serial.print(F(" HL=")); Serial.print(humLow);
    Serial.print(F(" GAS=")); Serial.print(gasMcu);
    Serial.print(F(" AIR=")); Serial.print(airBad);
    Serial.print(F(" FIRE=")); Serial.print(fire);
    Serial.print(F(" | CLASS=")); Serial.print(classOn ? F("ON") : F("OFF"));
    Serial.print(F(" FAN_OUT=")); Serial.print(fanOut);
    Serial.print(F(" EVAC=")); Serial.print(evac);
    Serial.print(F(" DANGER2=")); Serial.print(danger2);
    Serial.print(F(" | WIN=")); Serial.print(angWin); Serial.print(F(" DOOR=")); Serial.print(angDoor);
    Serial.println(warmedUp ? F("") : F(" (warm-up: kept closed)"));

#if USE_LCD
    // ALL values at once, with units (14 Dec)
    // line 1: "23.4C 45% ON  EV"   (EV = EVACUATE on, -- = off)
    // line 2: "G:4ppm A:403ppm"   (G = gas, LPG ppm; A = air, CO2 ppm; both estimated;
    //          the fan state is shown by the FAN LED on the panel)
    //         "!!!  FIRE  !!!" during fire, "Warm-up     25s" during warm-up
    char tb[7], hb[6], tmp[28], l1[17], l2[17];
    if (isnan(temperature)) strcpy(tb, "--.-C");
    else {
      int t10 = (int)(temperature * 10.0 + 0.5);
      snprintf(tb, sizeof tb, "%d.%dC", t10 / 10, t10 % 10);
    }
    if (isnan(humidity)) strcpy(hb, "--%");
    else snprintf(hb, sizeof hb, "%d%%", (int)(humidity + 0.5));
    snprintf(tmp, sizeof tmp, "%-5s %-4s%-4s%s", tb, hb, classOn ? "ON" : "OFF", evac ? "EV" : "--");
    snprintf(l1, sizeof l1, "%-16s", tmp);

    if (fire) {
      snprintf(tmp, sizeof tmp, "!!!  FIRE  !!!");
    } else if (!warmedUp || gasBase < 0 || aqBase < 0) {
      snprintf(tmp, sizeof tmp, "Warm-up     %lus", (MQ2_WARMUP_MS > now ? (MQ2_WARMUP_MS - now) / 1000UL : 0UL));
    } else {
      char gb[6], ab[6];
      fmt3(lpgPpm(gasRaw, gasBase), gb, sizeof gb);
      fmt3(co2Ppm(aqRaw, aqBase), ab, sizeof ab);
      // G = gas (MQ-2), A = air quality (MQ-135); both values carry their unit
      snprintf(tmp, sizeof tmp, "G:%sppm A:%sppm", gb, ab);
      if (strlen(tmp) > 16) snprintf(tmp, sizeof tmp, "G%sppm A%sppm", gb, ab);
    }
    snprintf(l2, sizeof l2, "%-16s", tmp);

    lcd.setCursor(0, 0); lcd.print(l1);   // no lcd.clear(): no flicker
    lcd.setCursor(0, 1); lcd.print(l2);
#endif
  }
}
