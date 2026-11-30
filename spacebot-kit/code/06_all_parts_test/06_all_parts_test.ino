// 06 All parts test: line sensors, ultrasonic distance, TCS3200 colour and the pickup servo, all connected together.
// Open the Serial Monitor at 115200 baud. Each line shows: S1..S5 | distance | R G B.
// The servo moves up, then down, every 3 seconds. Keep fingers clear of the arm.
// Run this once the whole rover is wired. Every part should respond while the others are connected.
const uint8_t LINE_PINS[5] = {2, 4, 5, 8, 11};
const uint8_t TRIG_PIN = 6, ECHO_PIN = 7;
const uint8_t SERVO_PIN = 10;
const uint8_t CS_S0 = 13, CS_S2 = 12, CS_S3 = A1, CS_OUT = A2;   // TCS3200 S1 is on D6 (Trig)
const int SERVO_REST = 20;    // arm up
const int SERVO_PICK = 120;   // arm down

int servoAngle = SERVO_REST;
unsigned long servoAt = 0, moveAt = 0, printAt = 0;

void servoPulse() {
  int pulse = map(servoAngle, 0, 180, 500, 2400);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pulse);
  digitalWrite(SERVO_PIN, LOW);
}

unsigned int pingCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, 4000UL);
  if (t == 0) return 999;
  return (unsigned int)(t / 58);
}

int readColour(uint8_t which) {          // 0 = red, 1 = green, 2 = blue
  if (which == 0)      { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, LOW);  }
  else if (which == 1) { digitalWrite(CS_S2, HIGH); digitalWrite(CS_S3, HIGH); }
  else                 { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, HIGH); }
  return (int)pulseIn(CS_OUT, LOW, 30000UL);
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  pinMode(CS_S0, OUTPUT); digitalWrite(CS_S0, HIGH);
  pinMode(CS_S2, OUTPUT); pinMode(CS_S3, OUTPUT); pinMode(CS_OUT, INPUT);
  for (uint8_t i = 0; i < 5; i++) pinMode(LINE_PINS[i], INPUT);
  Serial.println(F("All parts test: S1..S5 | distance cm | R G B (lower = more of that colour)"));
}

void loop() {
  if (millis() - servoAt >= 20) { servoAt = millis(); servoPulse(); }
  if (millis() - moveAt >= 3000) {
    moveAt = millis();
    servoAngle = (servoAngle == SERVO_REST) ? SERVO_PICK : SERVO_REST;
    Serial.print(F("servo -> ")); Serial.println(servoAngle);
  }
  if (millis() - printAt >= 700) {
    printAt = millis();
    unsigned int d = pingCm();
    int r = readColour(0), g = readColour(1), b = readColour(2);
    for (uint8_t i = 0; i < 5; i++) Serial.print(digitalRead(LINE_PINS[i]) == HIGH ? 1 : 0);
    Serial.print(F(" | "));
    Serial.print(d >= 999 ? 0 : d); Serial.print(F(" cm | "));
    Serial.print(r); Serial.print(' '); Serial.print(g); Serial.print(' '); Serial.println(b);
  }
}
