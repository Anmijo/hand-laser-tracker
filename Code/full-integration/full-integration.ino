#include <Servo.h>

Servo panServo;   // bottom servo - left/right
Servo tiltServo;  // top servo  - up/down

const int PAN_PIN  = 12;
const int TILT_PIN = 11;

// Tighten these later if your gimbal can't physically reach the extremes
const int PAN_MIN  = 0;
const int PAN_MAX  = 180;
const int TILT_MIN = 65;
const int TILT_MAX = 180;

int panAngle  = 90;
int tiltAngle = 90;

void setup() {
  Serial.begin(115200);

  panServo.attach(PAN_PIN);
  tiltServo.attach(TILT_PIN);

  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  Serial.println(F("Laser Servo Control Ready"));
  Serial.println(F("Commands:"));
  Serial.println(F("  p<angle>   pan  (0-180)   e.g. p120"));
  Serial.println(F("  t<angle>   tilt (0-180)   e.g. t60"));
  Serial.println(F("  m<p>,<t>   move both at once  e.g. m45,110"));
  Serial.println(F("  c          center both to 90"));
  Serial.println(F("  ?          print current angles"));
}

void loop() {
  if (Serial.available() == 0) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  char op = cmd.charAt(0);

  if (op == 'p') {
    int a = constrain(cmd.substring(1).toInt(), PAN_MIN, PAN_MAX);
    panAngle = a;
    panServo.write(panAngle);
    Serial.print(F("pan -> "));  Serial.println(panAngle);
  }
  else if (op == 't') {
    int a = constrain(cmd.substring(1).toInt(), TILT_MIN, TILT_MAX);
    tiltAngle = a;
    tiltServo.write(tiltAngle);
    Serial.print(F("tilt -> ")); Serial.println(tiltAngle);
  }
  else if (op == 'm') {
    int comma = cmd.indexOf(',');
    if (comma < 0) { Serial.println(F("usage: m<pan>,<tilt>")); return; }
    int p = constrain(cmd.substring(1, comma).toInt(), PAN_MIN, PAN_MAX);
    int t = constrain(cmd.substring(comma + 1).toInt(), TILT_MIN, TILT_MAX);
    panAngle = p; tiltAngle = t;
    panServo.write(panAngle);
    tiltServo.write(tiltAngle);
    Serial.print(F("move -> ")); Serial.print(panAngle);
    Serial.print(F(",")); Serial.println(tiltAngle);
  }
  else if (op == 'c') {
    panAngle = 90; tiltAngle = 90;
    panServo.write(panAngle);
    tiltServo.write(tiltAngle);
    Serial.println(F("centered"));
  }
  else if (op == '?') {
    Serial.print(F("pan="));  Serial.print(panAngle);
    Serial.print(F(" tilt=")); Serial.println(tiltAngle);
  }
  else {
    Serial.println(F("unknown. use p, t, m, c, or ?"));
  }
}
