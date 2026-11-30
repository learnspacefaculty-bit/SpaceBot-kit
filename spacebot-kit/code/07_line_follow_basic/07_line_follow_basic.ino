// 07 Simple line follow (Maker Line + motor shield only)
//
// The rover reads the five line sensors, finds the matching row in the RULES table and sets the two wheel speeds.
// Yellow line reads 0, black mat reads 1. X means "any value".
//
//   Maker Line S1..S5  -> Nano D2 D4 D5 D8 D11
//   Shield D5 -> D3 (right speed)   Shield D4 -> A0 (right direction)
//   Shield D6 -> D9 (left speed)    Shield D7 -> A3 (left direction)
//
// Try this: change one speed number in the table, upload, and watch how the rover reacts.

// ---------- Settings you can change ----------
const int SPEED_PERCENT = 100;   // 100 = speeds as written. Raise by 10 if the rover is slow to start (for example with a load).

const uint8_t X = 9;
struct Rule { uint8_t s1, s2, s3, s4, s5; int left, right; };
const Rule RULES[] = {
  // S1 S2 S3 S4 S5     Left, Right
  {  0, 0, 0, 0, 0,      100,  100 },   // all five on yellow -> straight
  {  X, 1, 0, 1, X,      100,  100 },   // line under S3 only          -> straight
  {  X, 0, 0, 0, X,      100,  100 },   // line under S2 S3 S4         -> straight
  {  X, 0, 0, 1, X,       70,  100 },   // line under S2 and S3        -> turn left (left wheel slower)
  {  X, 0, 1, 1, X,        0,  100 },   // line under S2 only          -> turn left more
  {  X, 1, 0, 0, X,      100,   70 },   // line under S3 and S4        -> turn right
  {  X, 1, 1, 0, X,      100,    0 },   // line under S4 only          -> turn right more
  {  1, 1, 1, 1, 0,      100,    0 },   // line under S5 only          -> turn right more
  {  0, 1, 1, 1, 1,        0,  100 },   // line under S1 only          -> turn left more
};
// When no row matches the rover has lost the line. It turns back toward the side the line was last on.
const int LOST_INNER = -50, LOST_OUTER = 80;
const int LOST_STRAIGHT_LEFT = 0, LOST_STRAIGHT_RIGHT = 0;

// ---------- Wiring and directions ----------
const bool S2_IS_ON_LEFT = true;         // set false if S2 is on the right side of your rover
const bool RIGHT_FORWARD_HIGH = false;   // Motor 1, direction wire on A0
const bool LEFT_FORWARD_HIGH  = true;    // Motor 2, direction wire on A3
const uint8_t LINE_PINS[5] = {2, 4, 5, 8, 11};
const uint8_t PWM1 = 3, DIR1 = A0;       // Motor 1 = RIGHT wheel
const uint8_t PWM2 = 9, DIR2 = A3;       // Motor 2 = LEFT wheel

// ---------- Program ----------
const uint8_t NUM_RULES = sizeof(RULES) / sizeof(RULES[0]);
const int TOP_SPEED = 190;               // upper limit for the 12 V pack
int lastTurn = 0;                        // -1 = last turned left, +1 = last turned right

void setOne(uint8_t pwm, uint8_t dir, bool forwardHigh, int speed) {
  speed = speed * SPEED_PERCENT / 100;
  speed = constrain(speed, -TOP_SPEED, TOP_SPEED);
  bool forward = speed >= 0;
  digitalWrite(dir, (forward == forwardHigh) ? HIGH : LOW);   // direction pin
  analogWrite(pwm, abs(speed));                               // speed pin (PWM)
}

void setWheels(int left, int right) {
  setOne(PWM2, DIR2, LEFT_FORWARD_HIGH, left);
  setOne(PWM1, DIR1, RIGHT_FORWARD_HIGH, right);
}

bool same(uint8_t want, uint8_t got) { return want == X || want == got; }

void setup() {
  for (uint8_t i = 0; i < 5; i++) pinMode(LINE_PINS[i], INPUT);
  pinMode(DIR1, OUTPUT); pinMode(PWM1, OUTPUT);
  pinMode(DIR2, OUTPUT); pinMode(PWM2, OUTPUT);
  setWheels(0, 0);
  delay(3000);                           // 3 seconds to place the rover on the line
}

void loop() {
  uint8_t s[5];
  for (uint8_t i = 0; i < 5; i++) s[i] = (digitalRead(LINE_PINS[i]) == HIGH) ? 1 : 0;

  bool matched = false;
  for (uint8_t i = 0; i < NUM_RULES; i++) {
    if (same(RULES[i].s1, s[0]) && same(RULES[i].s2, s[1]) && same(RULES[i].s3, s[2]) &&
        same(RULES[i].s4, s[3]) && same(RULES[i].s5, s[4])) {
      int l = RULES[i].left, r = RULES[i].right;
      if (!S2_IS_ON_LEFT) { int t = l; l = r; r = t; }
      setWheels(l, r);
      lastTurn = (l < r) ? -1 : (r < l) ? +1 : 0;
      matched = true;
      break;
    }
  }

  if (!matched) {
    if (lastTurn < 0)      setWheels(LOST_INNER, LOST_OUTER);
    else if (lastTurn > 0) setWheels(LOST_OUTER, LOST_INNER);
    else                   setWheels(LOST_STRAIGHT_LEFT, LOST_STRAIGHT_RIGHT);
  }
}
