// Receives "pan,tilt\n" in degrees over USB serial and moves two servos.
#include <Servo.h>

// Limits live here so a bad message from the PC can't drive the mount into its end stops.
// Keep in sync with PAN_LIMITS / TILT_LIMITS in follow.py.
const int PAN_MIN = 20, PAN_MAX = 160;
const int TILT_MIN = 50, TILT_MAX = 130;

Servo pan, tilt;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  pan.write(90);  // set the position before attach so the servos don't jump on power-up
  tilt.write(90);
  pan.attach(9);
  tilt.attach(10);
}

void loop() {
  if (!Serial.available()) return;
  int p = Serial.parseInt();
  int t = Serial.parseInt();
  if (Serial.read() != '\n') return;  // partial or garbled line: ignore rather than move to 0
  pan.write(constrain(p, PAN_MIN, PAN_MAX));
  tilt.write(constrain(t, TILT_MIN, TILT_MAX));
}
