// motor test: LEFT wheel forward, RIGHT wheel forward, both forward, spin right.
// Put the rover on a box so the wheels are in the air. Each step lasts 1.5 s, then 1 s stop.
// A wheel turns the wrong way: flip LEFT_FORWARD_HIGH / RIGHT_FORWARD_HIGH below.
const bool RIGHT_FORWARD_HIGH = false;   // Motor 1, direction wire on A0
const bool LEFT_FORWARD_HIGH  = true;    // Motor 2, direction wire on A3
const uint8_t PWM1 = 3, DIR1 = A0;       // Motor 1 = RIGHT wheel
const uint8_t PWM2 = 9, DIR2 = A3;       // Motor 2 = LEFT wheel
const int TEST_SPEED = 120;

void setOne(uint8_t pwm, uint8_t dir, bool forwardHigh, int speed) {
  bool forward = speed >= 0;
  digitalWrite(dir, (forward == forwardHigh) ? HIGH : LOW);
  analogWrite(pwm, abs(speed));
}
void setWheels(int left, int right) {
  setOne(PWM2, DIR2, LEFT_FORWARD_HIGH, left);
  setOne(PWM1, DIR1, RIGHT_FORWARD_HIGH, right);
}

void setup() {
  pinMode(DIR1, OUTPUT); pinMode(PWM1, OUTPUT);
  pinMode(DIR2, OUTPUT); pinMode(PWM2, OUTPUT);
  setWheels(0, 0);
  delay(3000);
}

void loop() {
  setWheels(TEST_SPEED, 0);           delay(1500); setWheels(0, 0); delay(1000);   // left wheel only
  setWheels(0, TEST_SPEED);           delay(1500); setWheels(0, 0); delay(1000);   // right wheel only
  setWheels(TEST_SPEED, TEST_SPEED);  delay(1500); setWheels(0, 0); delay(1000);   // both forward
  setWheels(TEST_SPEED, -TEST_SPEED); delay(1500); setWheels(0, 0); delay(1000);   // spin right
}
