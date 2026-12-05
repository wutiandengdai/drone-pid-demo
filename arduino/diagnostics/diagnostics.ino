/* Week 1 ONLY: manual servo calibration + ultrasonic distance diagnostic.
   NOT a closed-loop ball-and-beam controller. NO automatic servo chasing.

   UNO R3 D6=HC-SR04 TRIG, D7=ECHO, D9=servo signal.
   HC-SR04 VCC=UNO 5V, GND=UNO GND.
   Servo red=EXTERNAL regulated 5V (+), brown/black=external GND,
   orange/yellow=UNO D9; CONNECT external GND to UNO GND.
   Never connect servo external power (+) to D9 or UNO 5V pin.

   Serial monitor 115200 baud; newline ending; commands:
   L => servo 80 deg; C => 90 deg; R => 100 deg; ? => help
   Angle range limited during initial mechanism checkout.
*/
#include <Servo.h>

constexpr uint8_t TRIG_PIN = 6;
constexpr uint8_t ECHO_PIN = 7;
constexpr uint8_t SERVO_PIN = 9;
constexpr int SERVO_CENTER = 90;
constexpr int SERVO_OFFSET = 10;
constexpr unsigned long SENSOR_PERIOD_MS = 100;
constexpr unsigned long ECHO_TIMEOUT_US = 25000UL;

Servo beamServo;
unsigned long lastSampleMs = 0;
int servoAngle = SERVO_CENTER;

void applyAngle(int degrees) {
  servoAngle = constrain(degrees, SERVO_CENTER - SERVO_OFFSET,
                         SERVO_CENTER + SERVO_OFFSET);
  beamServo.write(servoAngle);
  Serial.print(F("SERVO,angle_deg,"));
  Serial.println(servoAngle);
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  beamServo.attach(SERVO_PIN);
  applyAngle(SERVO_CENTER);
  Serial.println(F("WEEK1 diagnostic: L=80 C=90 R=100 ?=help"));
  Serial.println(F("DATA format: RANGE,time_ms,distance_cm,status"));
}

void loop() {
  while (Serial.available()) {
    const char command = Serial.read();
    if (command == 'L' || command == 'l') applyAngle(SERVO_CENTER - SERVO_OFFSET);
    if (command == 'C' || command == 'c') applyAngle(SERVO_CENTER);
    if (command == 'R' || command == 'r') applyAngle(SERVO_CENTER + SERVO_OFFSET);
    if (command == '?') Serial.println(F("L/C/R manual servo only; sensor every 100 ms"));
  }

  const unsigned long now = millis();
  if (now - lastSampleMs < SENSOR_PERIOD_MS) return;
  lastSampleMs = now;

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long us = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  // Sound speed about 0.0343 cm / microsecond, round-trip /2.
  const float distanceCm = us * 0.0343f * 0.5f;
  Serial.print(F("RANGE,"));
  Serial.print(now);
  Serial.print(',');
  if (us == 0 || distanceCm < 3.0f || distanceCm > 35.0f) {
    Serial.print(F("nan"));
    Serial.println(F(",INVALID"));
  } else {
    Serial.print(distanceCm, 2);
    Serial.println(F(",OK"));
  }
}
