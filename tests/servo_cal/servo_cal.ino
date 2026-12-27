// ===== SERVO CALIBRATION - Smart Classroom Monitor (MTE 293) =====
// Find the CLOSED and OPEN angles of the window and door servos.
// Serial Monitor: 9600 baud. Type ONE letter and press Enter:
//
//   WINDOW servo (D9):   a = -5 degrees    s = +5 degrees
//   DOOR   servo (D10):  k = -5 degrees    l = +5 degrees
//
// You can type several letters at once: "aaa" + Enter = -15 degrees.
// Write down the angle when the window/door is just CLOSED, and when it is OPEN.
// Then put the 4 numbers into classroom_monitor.ino (lines with WIN_CLOSED and DOOR_CLOSED).
//
// The servo is switched off 0.8 s after each move, so it never keeps pushing.

#include <Servo.h>

Servo win, door;
int aWin = 90, aDoor = 90;          // start in the middle (safe)
unsigned long tWin = 0, tDoor = 0;

void moveWin(int d) {
  aWin = constrain(aWin + d, 0, 180);
  if (!win.attached()) win.attach(9);
  win.write(aWin); tWin = millis();
}
void moveDoor(int d) {
  aDoor = constrain(aDoor + d, 0, 180);
  if (!door.attached()) door.attach(10);
  door.write(aDoor); tDoor = millis();
}
void show() {
  Serial.print(F("WINDOW = ")); Serial.print(aWin);
  Serial.print(F("     DOOR = ")); Serial.println(aDoor);
}

void setup() {
  Serial.begin(9600);
  Serial.println();
  Serial.println(F("====== SERVO CALIBRATION ======"));
  Serial.println(F("WINDOW: a = -5   s = +5"));
  Serial.println(F("DOOR:   k = -5   l = +5"));
  Serial.println(F("Both servos start at 90."));
  Serial.println(F("==============================="));
  moveWin(0); moveDoor(0);
  show();
}

void loop() {
  bool changed = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'a') { moveWin(-5);  changed = true; }
    if (c == 's') { moveWin(+5);  changed = true; }
    if (c == 'k') { moveDoor(-5); changed = true; }
    if (c == 'l') { moveDoor(+5); changed = true; }
    delay(150);                    // small pause between steps
  }
  if (changed) show();
  if (win.attached()  && millis() - tWin  > 800) win.detach();
  if (door.attached() && millis() - tDoor > 800) door.detach();
}
