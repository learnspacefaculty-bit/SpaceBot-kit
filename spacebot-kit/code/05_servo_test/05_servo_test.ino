// 05 Servo test (pickup arm)
// Type an angle from 0 to 180 in the Serial Monitor and press Enter. The arm moves to it.
// Open the Serial Monitor at 115200 baud with "Newline" selected.
//
// Find two angles and write them on your worksheet:
//   SERVO_REST = arm up, clear of the mat
//   SERVO_PICK = arm down, close to the object
// Start with small steps (for example 20, 40, 60) and keep fingers clear of the arm.
//
//   Signal -> D10     Power -> 5V     GND -> GND
// The pulses are made by hand (no Servo library) because the Servo library switches off PWM on D9,
// which drives the left motor in the mission sketch.
const uint8_t SERVO_PIN = 10;
int servoAngle = 20;
unsigned long servoAt = 0;

void servoPulse() {
  int pulse = map(servoAngle, 0, 180, 500, 2400);   // 0 degrees = 500 us, 180 degrees = 2400 us
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pulse);
  digitalWrite(SERVO_PIN, LOW);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  Serial.println(F("Servo test: type an angle 0 to 180"));
}

void loop() {
  if (millis() - servoAt >= 20) { servoAt = millis(); servoPulse(); }   // one pulse every 20 ms
  if (Serial.available()) {
    int a = Serial.parseInt();
    if (a >= 0 && a <= 180) {
      servoAngle = a;
      Serial.print(F("angle ")); Serial.println(servoAngle);
    }
  }
}
