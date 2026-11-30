/*
  spacebot - Arduino Nano
  Maker Line (5 digital outputs) + SHIELD-3AMOTOR + ultrasonic + pickup servo + TCS3200

  Yellow line gives 0, black mat gives 1.
  Following uses S2 S3 S4.

  ROUTE
    T1 right, T2 forward, T3 forward, T4 right, L1 right, L2 right.
    After L2 there are no more junctions: the rover only follows the curved yellow line.

  AFTER L2 ONLY (section 10)
    the ultrasonic is switched on
    something closer than OBJ_CM  ->  rover STOPS
    arm goes DOWN (servo SERVO_PICK)  ->  colour is READ  ->  arm goes back UP (servo SERVO_REST)
    only then the rover moves on along the line

  JUNCTION TYPES
    T_J     : T junction, S1 and S5 both yellow (0 X X X 0)
    L_RIGHT : L corner with the line going off to the RIGHT
    L_LEFT  : L corner with the line going off to the LEFT

  Motors
    RIGHT wheel = Motor 1,  LEFT wheel = Motor 2

  Wiring
    Maker Line S1 S2 S3 S4 S5     -> Nano D2 D4 D5 D8 D11
    Shield D5 (Motor 1 speed)     -> Nano D3
    Shield D4 (Motor 1 direction) -> Nano A0
    Shield D6 (Motor 2 speed)     -> Nano D9
    Shield D7 (Motor 2 direction) -> Nano A3
    Shield Vin -> Nano VIN,  Shield GND -> Nano GND
    Ultrasonic Trig D6, Echo D7
    Pickup servo signal D10
    TCS3200: S0 D13 (held HIGH), S1 D6 (same pin as Trig), S2 D12, S3 A1, OUT A2
    OLED (not used yet): SDA A4, SCL A5
    All GND wires to one common GND.
*/

// =====================================================================
//                     EDIT THESE
// =====================================================================

// ---------- 0. LOAD ----------
// EVERY wheel speed (following, turns, align, brake, lost) is multiplied by SPEED_PERCENT.
//   stalls or slow to start / turn  -> raise by 10      too fast, overshoots junctions -> lower by 10
const int SPEED_PERCENT = 125;

// RIGHT wheel only: extra percent on top of SPEED_PERCENT, for the whole run.
//   right wheel weak / stuck -> raise by 10      pulls off to the left -> lower by 5
const int RIGHT_TRIM = 135;

// From L1 on (L1, L2 and after) the wheels are balanced like the version where T4 worked:
// the right wheel only gets LATE_RIGHT_TRIM and the speed cap is LATE_TOP_SPEED, so a spin is equal on both wheels.
// T1, T2, T3, T4 and the stretch up to L1 are NOT changed (they use RIGHT_TRIM and TOP_SPEED).
//   L turns still struggle -> raise LATE_RIGHT_TRIM by 5      turns go too far -> lower it by 5
const uint8_t LATE_ROW         = 5;     // from this junction row on (L1 = 5). 0 = off
const int     LATE_RIGHT_TRIM  = 100;
const int     LATE_TOP_SPEED   = 140;

// Any wheel speed that is not 0 is raised to at least this. 0 = off.
const int MIN_PWM = 0;

// Kick: when the rover rolls on from T2 / T3, both wheels get this speed for KICK_MS first.
const int KICK_SPEED = 130;
const unsigned int KICK_MS = 80;

// ONLY between T2 and T3: both wheels get SEG_PERCENT, the right wheel SEG_RIGHT_TRIM on top,
// and hard right-turn rows (right wheel 0) use SEG_RIGHT_BACK. 0 = off.
const uint8_t SEG_ROW         = 3;     // the junction being waited for (T3 = row 3)
const int     SEG_PERCENT     = 120;
const int     SEG_RIGHT_TRIM  = 100;
const int     SEG_RIGHT_BACK  = -70;

// ---------- 1. LINE FOLLOWING ----------
// S1 S2 S3 S4 S5:   0 = yellow,  1 = black,  X = don't care
// Then LEFT and RIGHT wheel speeds (minus = backwards). First matching row from the top is used.
const uint8_t X = 9;

struct Rule { uint8_t s1, s2, s3, s4, s5; int left, right; };

const Rule RULES[] = {
  // S1 S2 S3 S4 S5     Left, Right
  {  0, 0, 0, 0, 0,       90,   90 },   // all five yellow (just after a junction) -> straight

  {  X, 1, 0, 1, X,       90,   90 },   // yellow under S3 only   -> straight
  {  X, 0, 0, 0, X,       90,   90 },   // yellow under S2 S3 S4  -> straight

  {  X, 0, 0, 1, X,       60,   90 },   // yellow under S2 + S3   -> turn left
  {  X, 0, 1, 1, X,        0,   90 },   // yellow under S2 only   -> turn left hard

  {  X, 1, 0, 0, X,       90,   60 },   // yellow under S3 + S4   -> turn right
  {  X, 1, 1, 0, X,       90,    0 },   // yellow under S4 only   -> turn right hard

  {  1, 1, 1, 1, 0,       90,    0 },   // yellow under S5 only   -> turn right hard
  {  0, 1, 1, 1, 1,        0,   90 },   // yellow under S1 only   -> turn left hard
};

// ---------- 2. LINE LOST (all black) ----------
// It turns toward the side the line was LAST on, until a row matches again.
const int LOST_INNER = -60;
const int LOST_OUTER =  90;
// Only if it has never turned since the start:
const int LOST_STRAIGHT_LEFT  = -70;
const int LOST_STRAIGHT_RIGHT = -70;

// ---------- 3. THE JUNCTIONS, ONE ROW EACH ----------
//                              S1 S2 S3 S4 S5
const uint8_t T_JUNCTION[5] = {  0, X, X, X, 0 };

// A T junction also counts when S1 and S5 were both yellow within this time of each other. 0 = off
const unsigned long JUNCTION_WINDOW_MS = 100;

const char T_J = 'T', L_RIGHT = 'r', L_LEFT = 'l';   // the junction types (do not edit this line)

// Type       : T_J, L_RIGHT or L_LEFT (the rover watches for the type of the NEXT row only)
// Action     : 'R' = turn right, 'L' = turn left, 'F' = go forward, 'S' = stop for good
// Skip ms    : this junction is not looked for until this long after the previous one is done
// Stop ms    : how long it waits on the junction first
// Brake spd / Brake ms : short pulse against the motors that stops it (longer = stops shorter)
// Fwd ms     : R / L -> straight roll BEFORE the spin.  F -> extra roll after the junction line
// Fwd speed  : speed of that roll (F rows: the push that gets it moving again)
// Turn speed : spin speed
// Look ms    : how long it spins before it starts looking
// Black ms   : L corner rows: how long all five must read black before it counts
// Pattern ms : L corner rows: corner pattern (section 5a) seen this long counts. 0 = not used
struct Junction {
  char type; char action;
  unsigned int skipMs, stopMs; int brakeSpeed; unsigned int brakeMs;
  unsigned int fwdMs; int fwdSpeed, turnSpeed; unsigned int lookMs;
  unsigned int blackMs, patMs;
};

const Junction JUNCTIONS[] = {
  //  Type     Action  Skip ms  Stop ms  Brake spd  Brake ms  Fwd ms  Fwd speed  Turn speed  Look ms  Black ms  Pattern ms
  {  T_J,       'R',    1500,    2000,      85,        65,       0,      75,        95,        250,       0,        0 },   // T1
  {  T_J,       'F',       0,    2000,      85,        65,       0,     100,         0,          0,       0,        0 },   // T2
  {  T_J,       'F',       0,    2000,      85,        65,       0,     100,         0,          0,       0,        0 },   // T3
  {  T_J,       'R',       0,    2000,      96,       100,       0,      75,        95,        250,       0,        0 },   // T4
  {  L_RIGHT,   'R',    1500,    2000,      96,       130,       0,      75,        95,        150,      80,        0 },   // L1 (stops early at the curve after T4 -> raise Skip ms by 250; drives past the corner -> lower it by 250)
  {  L_RIGHT,   'R',       0,    2000,      96,       130,       0,      75,        95,        150,      80,        0 },   // L2 (last junction)
  // After the last row it only follows the line.
};

// ---------- 4. WHEN THE SPIN ENDS (every turn) ----------
// It keeps spinning until the rover is straight on the new line (STRICT row below).
// If that is not seen in time, ANY ONE of these rows ends it.
const uint8_t RIGHT_TURN_END[][5] = {
  // S1 S2 S3 S4 S5
  {  X, X, 0, 0, X },
  {  X, X, 0, X, X },
  {  X, X, X, 0, X },
};
const uint8_t LEFT_TURN_END[][5] = {
  // S1 S2 S3 S4 S5
  {  X, 0, 0, X, X },
  {  X, X, 0, X, X },
  {  X, 0, X, X, X },
};

//                                   S1 S2 S3 S4 S5
const uint8_t TURN_STRICT_END[5] = {  X, 1, 0, 1, X };
const unsigned long STRICT_SEE_MS = 60;
// Rows of the junction list whose spin ends as soon as S3 or S4 sees yellow (T1 = 1, T4 = 4). 0 = none.
const uint8_t SOFT_END_ROW   = 1;
const uint8_t SOFT_END_ROW_2 = 4;
const uint8_t SOFT_END_LAST  = 4;
const unsigned long SOFT_SEE_MS = 60;       // the turn-end row must stay true this long (same as the working T1 to T4 version)
const unsigned long STRICT_MAX_MS = 2500;

const unsigned long SEE_LINE_MS        = 120;
const unsigned long AFTER_TURN_STOP_MS = 500;

const unsigned long TURN_BRAKE_MS   = 30;
const unsigned long TURN_TIMEOUT_MS = 6000;  // if a turn never finishes: stop and blink
const unsigned long CLEAR_MAX_MS    = 600;

// ---------- 5. L JUNCTIONS ONLY ----------
// 5a. A CORNER counts when ANY ONE of these happens:
//       all five BLACK for that row's "Black ms"
//       all five BRIGHT for L_EDGE_MS (floor past the mat edge)
//       the corner pattern below for that row's "Pattern ms" (0 = not used)
const unsigned long L_EDGE_MS              = 40;
//                                    S1 S2 S3 S4 S5
const uint8_t L_RIGHT_JUNCTION[5] = {  1, X, 0, 0, 0 };
const uint8_t L_LEFT_JUNCTION[5]  = {  0, 0, 0, X, 1 };
const unsigned long L_CONFIRM_MS           = 400;
const unsigned long L_END_AFTER_PATTERN_MS = 0;     // 0 = off

// 5b. A SIDE BRANCH (L row with action F)
const uint8_t L_RIGHT_BRANCH[][5] = {
  {  X, X, X, X, 0 },
};
const uint8_t L_LEFT_BRANCH[][5] = {
  {  0, X, X, X, X },
};
const unsigned long L_SEE_MS = 5;
const unsigned long BRANCH_WATCH_AFTER_MS = 100;

// 5c. The turn at an L: first the middle sensors must be on the black mat, then it looks for yellow.
//                                 S1 S2 S3 S4 S5
const uint8_t L_TURN_ON_MAT[5] = {  X, 1, 1, 1, X };
const unsigned long L_ON_MAT_MS = 30;

// ---------- 6. ALIGN TO THE LINE (right after a turn) ----------
const Rule ALIGN_RULES[] = {
  // S1 S2 S3 S4 S5     Left, Right
  {  X, 1, 0, 1, X,       70,   70 },   // S3 only  -> slow straight
  {  X, 0, 0, 0, X,       70,   70 },   // S2 S3 S4 -> slow straight

  {  X, 0, 0, 1, X,        0,   80 },   // S2 + S3  -> turn left
  {  X, 0, 1, 1, X,      -70,   80 },   // S2 only  -> spin left

  {  X, 1, 0, 0, X,       80,    0 },   // S3 + S4  -> turn right
  {  X, 1, 1, 0, X,       80,  -70 },   // S4 only  -> spin right

  {  1, 1, 1, 1, 0,       80,  -70 },   // S5 only  -> spin right
  {  0, 1, 1, 1, 1,      -70,   80 },   // S1 only  -> spin left
};
const int ALIGN_LOST_SPIN         = 80;
const unsigned long ALIGN_DONE_MS = 300;
const unsigned long ALIGN_MAX_MS  = 3000;

// ---------- 7. WHEN JUNCTIONS ARE WATCHED FOR ----------
const unsigned long START_IGNORE_MS = 1000;
//   next junction missed       -> lower REARM_MAX_MS (try 800)
//   same junction counted twice -> raise REARM_MAX_MS (try 2000)
const unsigned long REARM_ON_LINE_MS = 200;
const unsigned long REARM_MAX_MS     = 1200;

// ---------- 8. SENSOR SIDE ----------
const bool S2_IS_ON_LEFT = true;

// ---------- 9. IF A WHEEL RUNS BACKWARDS ----------
const bool RIGHT_FORWARD_HIGH = false;   // Motor 1, direction wire on A0
const bool LEFT_FORWARD_HIGH  = true;    // Motor 2, direction wire on A3

// ---------- PINS ----------
const uint8_t LINE_PINS[5] = {2, 4, 5, 8, 11};   // Maker Line S1..S5
const uint8_t PWM1 = 3,  DIR1 = A0;              // Motor 1 = RIGHT wheel (shield D5, D4)
const uint8_t PWM2 = 9,  DIR2 = A3;              // Motor 2 = LEFT wheel  (shield D6, D7)
const uint8_t TRIG_PIN = 6, ECHO_PIN = 7;
const uint8_t SERVO_PIN = 10;
const uint8_t CS_S0 = 13, CS_S2 = 12, CS_S3 = A1, CS_OUT = A2;   // TCS3200 S1 is on D6 (Trig), idles LOW

// ---------- 9b. SERIAL MONITOR ----------
// Prints only when something changes. Set the Serial Monitor to DEBUG_BAUD. false = prints nothing.
const bool DEBUG = false;
const long DEBUG_BAUD = 115200;

// ---------- 10. OBJECT, ARM, COLOUR (only after L2) ----------
// SOLUTION: this version dodges a RED object (ACT_RED = 'D'). Tune the DODGE_STEPS on your own track.
const bool OBJ_ENABLE = true;
const uint8_t OBJ_AFTER_ROW = 6;             // ultrasonic is switched on once this many junctions are done (L2 = 6)
const unsigned int OBJ_CM = 6;               // closer than this (2 pings in a row) -> stop, arm down, read colour, arm up
const unsigned long PING_EVERY_MS = 60;
const unsigned long OBJ_COOLDOWN_MS = 0;     // nothing is pinged while it stops / arm moves; pinging restarts when line following restarts. Raise this if it stops again at the same object

// Pickup servo (signal D10). Angles 0..180: set these on the rover.
const int SERVO_REST = 20;                   // arm UP / closed back (the servo is not driven at all until L2 is done)
const int SERVO_PICK = 120;                  // arm DOWN / deployed
const unsigned int SERVO_MOVE_MS = 700;      // time given to the servo to reach an angle
const unsigned long ARM_SETTLE_MS = 400;     // arm is down: wait this long before reading the colour

// After the arm is back up, what each colour does: 'D' = dodge (steps below), 'W' = wait WAIT_MS, 'N' = nothing, just move on
const char ACT_YELLOW = 'N';
const char ACT_RED    = 'D';
const char ACT_GREEN  = 'N';
const unsigned long WAIT_MS = 2000;

// Dodge: each row = left wheel, right wheel, ms.
struct Step { int left, right; unsigned int ms; };
const Step DODGE_STEPS[] = {
  //  Left  Right   ms
  {   -80,   -80,  300 },    // back off
  {    90,   -90,  350 },    // spin right
  {    90,    90,  700 },    // forward
  {   -90,    90,  350 },    // spin left
  {    90,    90,  900 },    // forward, past the object
  {   -90,    90,  350 },    // spin left
  {    90,    90,  700 },    // forward back to the line
  {    90,   -90,  350 },    // spin right (facing along the line again)
};
const uint8_t NUM_DODGE = sizeof(DODGE_STEPS) / sizeof(DODGE_STEPS[0]);

// Colours read by the TCS3200 (lower number = more of that colour). From your calibration.
struct Ref { int r, g, b; char name; };
const Ref REFS[] = {
  {  81, 103, 134, 'Y' },    // yellow
  { 111, 213, 162, 'R' },    // red
  { 255, 162, 169, 'G' },    // green
  { 425, 400, 315, 'N' },    // nothing under the sensor
};
const uint8_t NUM_REFS = sizeof(REFS) / sizeof(REFS[0]);

// =====================================================================
//                     NO NEED TO EDIT BELOW
// =====================================================================

const uint8_t NUM_RULES     = sizeof(RULES) / sizeof(RULES[0]);
const uint8_t NUM_ALIGN     = sizeof(ALIGN_RULES) / sizeof(ALIGN_RULES[0]);
const uint8_t NUM_JUNCTIONS = sizeof(JUNCTIONS) / sizeof(JUNCTIONS[0]);
const uint8_t NUM_RIGHT_END = sizeof(RIGHT_TURN_END) / sizeof(RIGHT_TURN_END[0]);
const uint8_t NUM_LEFT_END  = sizeof(LEFT_TURN_END) / sizeof(LEFT_TURN_END[0]);
const uint8_t NUM_R_BRANCH  = sizeof(L_RIGHT_BRANCH) / sizeof(L_RIGHT_BRANCH[0]);
const uint8_t NUM_L_BRANCH  = sizeof(L_LEFT_BRANCH) / sizeof(L_LEFT_BRANCH[0]);
const uint8_t ALL_BLACK[5]  = {1, 1, 1, 1, 1};
const uint8_t ALL_BRIGHT[5] = {0, 0, 0, 0, 0};
const int TOP_SPEED = 190;          // speed limit for a 12 V pack

int lastSide = 0;                   // side the line was LAST on: -1 = left, +1 = right, 0 = never turned yet
uint8_t jCount = 0;                 // junctions done so far (the next one is row jCount of the list)
bool finished = false;

bool armed = false;                 // true = junctions are being watched for
bool afterJunction = false;
bool junctionWaiting = false;       // true = the next junction was already seen during the align step
unsigned long armAt = 0;
unsigned long onLineSince = 0;
unsigned long notBefore = 0;        // the next junction is not looked for before this time ("Skip ms")

unsigned long s1YellowAt = 0;       // when S1 was last on yellow (0 = not since the watch came on)
unsigned long s5YellowAt = 0;       // when S5 was last on yellow
unsigned long allBlackSince = 0;
unsigned long allBrightSince = 0;
unsigned long lPatternAt = 0;
unsigned long patSince = 0;
unsigned long lRowSince = 0;
int leftNow = 0, rightNow = 0;      // last wheel speeds asked for (for the Serial Monitor)

// ================= MOTORS =================
void setOne(uint8_t pwm, uint8_t dir, bool forwardHigh, int speed) {
  speed = speed * SPEED_PERCENT / 100;
  bool late = (LATE_ROW > 0) && (jCount >= LATE_ROW);    // L1 onwards
  if (dir == DIR1) speed = speed * (late ? LATE_RIGHT_TRIM : RIGHT_TRIM) / 100;   // right wheel extra
  if (speed > 0 && speed < MIN_PWM) speed = MIN_PWM;
  if (speed < 0 && speed > -MIN_PWM) speed = -MIN_PWM;
  int top = late ? LATE_TOP_SPEED : TOP_SPEED;
  speed = constrain(speed, -top, top);
  bool forward = speed >= 0;
  digitalWrite(dir, (forward == forwardHigh) ? HIGH : LOW);
  analogWrite(pwm, abs(speed));
}

void setWheels(int left, int right) {
  leftNow = left; rightNow = right;
  setOne(PWM2, DIR2, LEFT_FORWARD_HIGH,  left);    // Motor 2 = left
  setOne(PWM1, DIR1, RIGHT_FORWARD_HIGH, right);   // Motor 1 = right
}

// ================= SENSORS =================
// s[0] = S1 ... s[4] = S5, 0 = yellow, 1 = black
void readSensors(uint8_t s[5]) {
  for (uint8_t i = 0; i < 5; i++) s[i] = (digitalRead(LINE_PINS[i]) == HIGH) ? 1 : 0;
}

bool yellowNow(uint8_t n) { return digitalRead(LINE_PINS[n - 1]) == LOW; }

bool same(uint8_t want, uint8_t got) { return want == X || want == got; }

bool rowMatches(const uint8_t row[5], uint8_t s[5]) {
  for (uint8_t i = 0; i < 5; i++) if (!same(row[i], s[i])) return false;
  return true;
}

bool anyRowMatches(const uint8_t rows[][5], uint8_t count, uint8_t s[5]) {
  for (uint8_t i = 0; i < count; i++) if (rowMatches(rows[i], s)) return true;
  return false;
}

bool ruleMatches(const Rule &r, uint8_t s[5]) {
  return same(r.s1, s[0]) && same(r.s2, s[1]) && same(r.s3, s[2]) &&
         same(r.s4, s[3]) && same(r.s5, s[4]);
}

// properly on a plain line: both side sensors black, and a middle sensor on yellow
bool onPlainLine(uint8_t s[5]) {
  return s[0] == 1 && s[4] == 1 && (s[1] == 0 || s[2] == 0 || s[3] == 0);
}

// Is the NEXT junction in the list an L side branch (an L row with action F)?
bool nextIsSideBranch() {
  if (jCount >= NUM_JUNCTIONS) return false;
  return JUNCTIONS[jCount].type != T_J && JUNCTIONS[jCount].action == 'F';
}

// T junction: the sensors match the T_JUNCTION row now, or S1 and S5 were both yellow within JUNCTION_WINDOW_MS
bool isTJunction(uint8_t s[5]) {
  if (rowMatches(T_JUNCTION, s)) return true;
  if (JUNCTION_WINDOW_MS == 0) return false;
  if (s1YellowAt == 0 || s5YellowAt == 0) return false;
  unsigned long gap = (s1YellowAt > s5YellowAt) ? (s1YellowAt - s5YellowAt) : (s5YellowAt - s1YellowAt);
  unsigned long newest = (s1YellowAt > s5YellowAt) ? s1YellowAt : s5YellowAt;
  return gap <= JUNCTION_WINDOW_MS && (millis() - newest) <= JUNCTION_WINDOW_MS;
}

// L junction.
//   corner      (row action R or L): the line has ENDED (all black / all bright), or the pattern if used
//   side branch (row action F)     : a branch row matches
bool isLJunction(uint8_t s[5], const Junction &j) {
  unsigned long now = millis();
  bool toRight = (j.type == L_RIGHT);
  bool corner  = (j.action == 'R' || j.action == 'L');

  if (!corner) {
    bool rowNow = toRight ? anyRowMatches(L_RIGHT_BRANCH, NUM_R_BRANCH, s)
                          : anyRowMatches(L_LEFT_BRANCH,  NUM_L_BRANCH,  s);
    if (rowNow) {
      if (lRowSince == 0) lRowSince = now;
      else if (now - lRowSince >= L_SEE_MS) return true;
    } else {
      lRowSince = 0;
    }
    return false;
  }

  // corner: note when the corner pattern is seen
  if (rowMatches(toRight ? L_RIGHT_JUNCTION : L_LEFT_JUNCTION, s)) {
    lPatternAt = now;
    if (patSince == 0) patSince = now;
    if (j.patMs > 0 && now - patSince >= j.patMs) return true;
  } else {
    patSince = 0;
  }
  bool patternJustSeen = (lPatternAt != 0) && (now - lPatternAt <= L_CONFIRM_MS);

  // the line has ended onto black mat
  if (rowMatches(ALL_BLACK, s)) {
    if (allBlackSince == 0) allBlackSince = now;
    unsigned long blackFor = now - allBlackSince;
    if (L_END_AFTER_PATTERN_MS > 0 && patternJustSeen && blackFor >= L_END_AFTER_PATTERN_MS) return true;
    if (blackFor >= j.blackMs) return true;
  } else {
    allBlackSince = 0;
  }

  // the line has ended at the mat edge: all five sensors bright
  if (rowMatches(ALL_BRIGHT, s)) {
    if (allBrightSince == 0) allBrightSince = now;
    else if (L_EDGE_MS > 0 && now - allBrightSince >= L_EDGE_MS) return true;
  } else {
    allBrightSince = 0;
  }
  return false;
}

// Is the rover on the junction it is waiting for (the type of the next row in the list)?
bool isNextJunction(uint8_t s[5]) {
  if (jCount >= NUM_JUNCTIONS) return false;          // list finished: only follow the line
  if (millis() < notBefore) {                         // this row's "Skip ms" has not passed yet
    allBlackSince = 0;
    allBrightSince = 0;
    lPatternAt = 0;
    patSince = 0;
    lRowSince = 0;
    return false;
  }
  if (JUNCTIONS[jCount].type == T_J) return isTJunction(s);
  return isLJunction(s, JUNCTIONS[jCount]);
}

// ================= LINE FOLLOWING =================
void followLine(uint8_t s[5]) {
  for (uint8_t i = 0; i < NUM_RULES; i++) {
    if (ruleMatches(RULES[i], s)) {
      int l = RULES[i].left, r = RULES[i].right;
      if (!S2_IS_ON_LEFT) { int t = l; l = r; r = t; }
      if (SEG_ROW > 0 && jCount == SEG_ROW - 1) {              // between T2 and T3 only
        if (r == 0 && l > 0) r = SEG_RIGHT_BACK;               // hard right turn: right wheel backwards
        l = l * SEG_PERCENT / 100;
        r = (r > 0) ? r * SEG_PERCENT / 100 * SEG_RIGHT_TRIM / 100 : r * SEG_PERCENT / 100;
      }
      setWheels(l, r);
      // remember the side of the last TURN. A straight row does not erase it.
      if (l < r)      lastSide = -1;
      else if (r < l) lastSide = +1;
      return;
    }
  }

  // no row matched (line lost): turn toward the side the line was last on
  if (lastSide < 0)      setWheels(LOST_INNER, LOST_OUTER);
  else if (lastSide > 0) setWheels(LOST_OUTER, LOST_INNER);
  else                   setWheels(LOST_STRAIGHT_LEFT, LOST_STRAIGHT_RIGHT);
}

// ================= JUNCTION MOVES =================
// Roll straight until S1 and S5 are both back on black, then extraMs more. The motors are left running.
void rollStraight(int speed, unsigned int extraMs) {
  setWheels(KICK_SPEED, KICK_SPEED);
  delay(KICK_MS);
  setWheels(speed, speed);
  unsigned long t0 = millis();
  while (millis() - t0 < CLEAR_MAX_MS) {
    if (!yellowNow(1) && !yellowNow(5)) break;
  }
  delay(extraMs);
}

// Right after a turn: use the slow ALIGN table until the rover is straight on the line.
// dir = the side it just turned to (-1 left, +1 right): if the line is lost it spins that way.
void alignToLine(int dir) {
  uint8_t s[5];
  int side = dir;
  unsigned long t0 = millis();
  unsigned long straightSince = 0;
  lRowSince = 0;

  while (millis() - t0 < ALIGN_MAX_MS) {
    readSensors(s);

    // straight on the line (first row of the table) for ALIGN_DONE_MS -> aligned, finished
    if (ruleMatches(ALIGN_RULES[0], s)) {
      if (straightSince == 0) straightSince = millis();
      else if (millis() - straightSince >= ALIGN_DONE_MS) break;
    } else {
      straightSince = 0;
    }

    // a side branch right after the turn: watch for it once straight for BRANCH_WATCH_AFTER_MS
    if (nextIsSideBranch() && millis() >= notBefore &&
        straightSince != 0 && millis() - straightSince >= BRANCH_WATCH_AFTER_MS) {
      if (isLJunction(s, JUNCTIONS[jCount])) {
        junctionWaiting = true;
        break;
      }
    } else {
      lRowSince = 0;
    }

    bool matched = false;
    for (uint8_t i = 0; i < NUM_ALIGN; i++) {
      if (ruleMatches(ALIGN_RULES[i], s)) {
        int l = ALIGN_RULES[i].left, r = ALIGN_RULES[i].right;
        if (!S2_IS_ON_LEFT) { int t = l; l = r; r = t; }
        setWheels(l, r);
        if (l < r)      side = -1;
        else if (r < l) side = +1;
        matched = true;
        break;
      }
    }
    if (!matched) {
      // line not under the sensors: spin on the spot toward the side it was last seen
      if (side > 0) setWheels(ALIGN_LOST_SPIN, -ALIGN_LOST_SPIN);
      else          setWheels(-ALIGN_LOST_SPIN, ALIGN_LOST_SPIN);
    }
  }
  lastSide = side;
}

// Stop and blink: a turn never found the line. It does NOT drive forward.
void giveUp() {
  setWheels(0, 0);
  finished = true;
  if (DEBUG) Serial.println(F("GIVE UP: turn never found the line"));
  for (uint8_t i = 0; i < 20; i++) {
    digitalWrite(LED_BUILTIN, i % 2);
    delay(150);
  }
}

void turn(int dir, const Junction &j) {      // dir: -1 = left, +1 = right
  // straight roll first, ONLY if this junction's "Fwd ms" is not 0
  if (j.fwdMs > 0) {
    rollStraight(j.fwdSpeed, j.fwdMs);
    setWheels(0, 0);
    delay(300);
  }

  // spin on the spot (no forward movement)
  if (dir > 0) setWheels(j.turnSpeed, -j.turnSpeed);
  else         setWheels(-j.turnSpeed, j.turnSpeed);
  delay(j.lookMs);

  uint8_t s[5];

  // L junction only: first wait until the middle sensors are on the black mat
  if (j.type != T_J) {
    unsigned long m0 = millis();
    unsigned long matSince = 0;
    while (millis() - m0 < TURN_TIMEOUT_MS) {
      readSensors(s);
      if (rowMatches(L_TURN_ON_MAT, s)) {
        if (matSince == 0) matSince = millis();
        else if (millis() - matSince >= L_ON_MAT_MS) break;
      } else {
        matSince = 0;
      }
    }
  }

  // keep spinning until the rover is straight on the new line (strict row, STRICT_SEE_MS);
  // after STRICT_MAX_MS any turn-end row of section 4 for SEE_LINE_MS is accepted instead
  unsigned long t0 = millis();
  unsigned long lineSince = 0;
  bool onLine = false;
  while (!onLine && millis() - t0 < TURN_TIMEOUT_MS) {
    readSensors(s);
    bool softRow = ((SOFT_END_ROW > 0) && (jCount == SOFT_END_ROW)) || ((SOFT_END_ROW_2 > 0) && (jCount >= SOFT_END_ROW_2) && (jCount <= SOFT_END_LAST));   // jCount is already the next row here
    bool strictPhase = ((millis() - t0) < STRICT_MAX_MS) && !softRow;
    bool match;
    if (strictPhase) match = rowMatches(TURN_STRICT_END, s);
    else             match = (dir > 0) ? anyRowMatches(RIGHT_TURN_END, NUM_RIGHT_END, s)
                                       : anyRowMatches(LEFT_TURN_END,  NUM_LEFT_END,  s);
    unsigned long needMs = strictPhase ? STRICT_SEE_MS : (softRow ? SOFT_SEE_MS : SEE_LINE_MS);
    if (match) {
      if (lineSince == 0) lineSince = millis();
      else if (millis() - lineSince >= needMs) onLine = true;
    } else {
      lineSince = 0;
    }
  }

  if (!onLine) { giveUp(); return; }

  // short pulse the other way so it stops dead
  if (TURN_BRAKE_MS > 0) {
    if (dir > 0) setWheels(-j.turnSpeed, j.turnSpeed);
    else         setWheels(j.turnSpeed, -j.turnSpeed);
    delay(TURN_BRAKE_MS);
  }
  setWheels(0, 0);
  delay(AFTER_TURN_STOP_MS);

  // straighten on the line with the slow ALIGN table, then normal line following takes over
  lastSide = dir;
  if (ALIGN_MAX_MS > 0) alignToLine(dir);
  if (DEBUG) Serial.println(F("TURN DONE"));
}

void handleJunction() {
  // 1. take this junction's row, and move on to the next one
  Junction j = JUNCTIONS[jCount];
  jCount++;
  if (DEBUG) {
    Serial.print(F("JUNCTION ")); Serial.print((int)jCount);
    Serial.print(F(" type ")); Serial.print(j.type);
    Serial.print(F(" action ")); Serial.println(j.action);
  }

  // 2. stop with this junction's brake
  if (j.brakeMs > 0) {
    setWheels(-j.brakeSpeed, -j.brakeSpeed);
    delay(j.brakeMs);
  }
  setWheels(0, 0);

  // 3. wait
  delay(j.stopMs > 0 ? j.stopMs : 100);

  // 4. do the action
  if (j.action == 'R')      turn(+1, j);
  else if (j.action == 'L') turn(-1, j);
  else if (j.action == 'S') { finished = true; return; }
  else                      rollStraight(j.fwdSpeed, j.fwdMs);

  // 5. ignore junctions for a moment so this one is not counted twice
  afterJunction = true;
  armed = false;
  onLineSince = 0;
  armAt = millis() + REARM_MAX_MS;
  allBlackSince = 0;
  allBrightSince = 0;
  lPatternAt = 0;
  patSince = 0;
  lRowSince = 0;
  s1YellowAt = 0;
  s5YellowAt = 0;
  notBefore = (jCount < NUM_JUNCTIONS) ? millis() + JUNCTIONS[jCount].skipMs : 0;
}

// ================= SERIAL MONITOR =================
uint8_t lastPat = 255;
int lastDist = -1;

void debugSensors(uint8_t s[5]) {        // S 00100 j3 L90 R90 = sensors S1..S5, junctions done, wheels
  uint8_t pat = 0;
  for (uint8_t i = 0; i < 5; i++) pat = (pat << 1) | s[i];
  if (pat == lastPat) return;
  lastPat = pat;
  Serial.print(F("S "));
  for (uint8_t i = 0; i < 5; i++) Serial.print((int)s[i]);
  Serial.print(F(" j")); Serial.print((int)jCount);
  Serial.print(F(" L")); Serial.print(leftNow);
  Serial.print(F(" R")); Serial.println(rightNow);
}

void debugDist(unsigned int d) {         // prints when the distance changes by 2 cm or more
  int v = (d >= 999) ? 999 : (int)d;
  if (v == 999) {
    if (lastDist != 999) Serial.println(F("D far"));
  } else if (lastDist == 999 || lastDist < 0 || abs(v - lastDist) >= 2) {
    Serial.print(F("D ")); Serial.println(v);
  }
  lastDist = v;
}

// ================= OBJECT, ARM, COLOUR =================
int servoAngle = SERVO_REST;
unsigned long servoAt = 0, lastPing = 0, objNotBefore = 0;
uint8_t objHits = 0;

// ---- servo (pulses by hand: the Servo library would switch off PWM on D9, the left motor) ----
void servoPulse() {
  int pulse = map(servoAngle, 0, 180, 500, 2400);
  digitalWrite(SERVO_PIN, HIGH);
  delayMicroseconds(pulse);
  digitalWrite(SERVO_PIN, LOW);
}
void servoHold() {                       // call often: keeps the servo holding its angle
  if (!OBJ_ENABLE || jCount < OBJ_AFTER_ROW) return;   // servo gets NO pulses until L2 is done
  if (millis() - servoAt >= 20) { servoAt = millis(); servoPulse(); }
}
void servoGo(int angle, unsigned int ms) {
  servoAngle = angle;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) { servoPulse(); delay(20); }
  servoAt = millis();
}

// ---- ultrasonic ----
unsigned int pingCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, 4000UL);   // about 60 cm max
  if (t == 0) return 999;
  return (unsigned int)(t / 58);
}

// ---- colour ----
int readColour(uint8_t which) {          // 0 = red, 1 = green, 2 = blue
  if (which == 0)      { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, LOW);  }
  else if (which == 1) { digitalWrite(CS_S2, HIGH); digitalWrite(CS_S3, HIGH); }
  else                 { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, HIGH); }
  return (int)pulseIn(CS_OUT, LOW, 30000UL);
}
char classifyOnce() {
  int r = readColour(0), g = readColour(1), b = readColour(2);
  long best = 2147483647L; char name = 'N';
  if (r != 0 && g != 0 && b != 0) {
    for (uint8_t i = 0; i < NUM_REFS; i++) {
      long d = labs((long)r - REFS[i].r) + labs((long)g - REFS[i].g) + labs((long)b - REFS[i].b);
      if (d < best) { best = d; name = REFS[i].name; }
    }
  }
  if (DEBUG) {
    Serial.print(F("RGB ")); Serial.print(r); Serial.print(' ');
    Serial.print(g); Serial.print(' '); Serial.print(b);
    Serial.print(F(" -> ")); Serial.println(name);
  }
  return name;
}
char seeColour() {                       // 3 matching reads in a row; the arm is held between reads
  char last = 0; uint8_t n = 0;
  for (uint8_t i = 0; i < 12; i++) {
    servoHold();
    char c = classifyOnce();
    if (c == last) n++; else { last = c; n = 1; }
    if (n >= 3) return c;
  }
  return 'N';
}

void objectInit() {
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  pinMode(SERVO_PIN, OUTPUT); digitalWrite(SERVO_PIN, LOW);
  pinMode(CS_S0, OUTPUT); digitalWrite(CS_S0, HIGH);   // S0 high, S1 low = 20%
  pinMode(CS_S2, OUTPUT); pinMode(CS_S3, OUTPUT); pinMode(CS_OUT, INPUT);
}

// stop -> arm down -> read colour -> arm up -> (optional colour action) -> the loop moves on
void handleObject() {
  setWheels(0, 0);
  if (DEBUG) Serial.println(F("OBJECT: stop, arm down"));
  servoGo(SERVO_PICK, SERVO_MOVE_MS);                          // 1. arm down
  unsigned long w = millis();
  while (millis() - w < ARM_SETTLE_MS) servoHold();

  char c = seeColour();                                        // 2. read the colour
  char act = 'N';
  if (c == 'Y') act = ACT_YELLOW; else if (c == 'R') act = ACT_RED; else if (c == 'G') act = ACT_GREEN;
  if (DEBUG) { Serial.print(F("COLOUR ")); Serial.print(c); Serial.print(F("  ACT ")); Serial.println(act); }

  servoGo(SERVO_REST, SERVO_MOVE_MS);                          // 3. arm back up
  if (DEBUG) Serial.println(F("ARM UP, moving on"));

  if (act == 'D') {                                            // 4. optional action, then move on
    for (uint8_t i = 0; i < NUM_DODGE; i++) {
      setWheels(DODGE_STEPS[i].left, DODGE_STEPS[i].right);
      delay(DODGE_STEPS[i].ms);
    }
    setWheels(0, 0);
  } else if (act == 'W') {
    unsigned long t = millis();
    while (millis() - t < WAIT_MS) servoHold();
  }
  objHits = 0;
  lastPing = millis();
  objNotBefore = millis() + OBJ_COOLDOWN_MS;
}

// ================= SETUP / LOOP =================
void setup() {
  if (DEBUG) { Serial.begin(DEBUG_BAUD); Serial.println(F("spacebot ready")); }
  for (uint8_t i = 0; i < 5; i++) pinMode(LINE_PINS[i], INPUT);
  pinMode(DIR1, OUTPUT); pinMode(PWM1, OUTPUT);
  pinMode(DIR2, OUTPUT); pinMode(PWM2, OUTPUT);
  setWheels(0, 0);
  objectInit();

  delay(3000);

  armed = false;
  afterJunction = false;
  armAt = millis() + START_IGNORE_MS;
  notBefore = millis() + JUNCTIONS[0].skipMs;
}

void loop() {
  if (finished) { setWheels(0, 0); return; }
  servoHold();

  uint8_t s[5];
  readSensors(s);

  // switch the junction watch back on
  if (!armed) {
    s1YellowAt = 0;                    // forget old side-sensor readings while the watch is off
    s5YellowAt = 0;
    lRowSince = 0;
    if (millis() >= armAt) armed = true;
    if (afterJunction) {
      if (nextIsSideBranch()) {
        armed = true;                  // side branch next: no waiting period
      } else if (onPlainLine(s)) {
        if (onLineSince == 0) onLineSince = millis();
        if (millis() - onLineSince >= REARM_ON_LINE_MS) armed = true;
      } else {
        onLineSince = 0;
      }
    }
  } else {
    // watch is on: note when each side sensor is on yellow
    if (s[0] == 0) s1YellowAt = millis();
    if (s[4] == 0) s5YellowAt = millis();
  }

  if (armed && isNextJunction(s)) {
    handleJunction();
    // the next junction (a side branch) was already seen while straightening: take it now
    while (junctionWaiting && !finished) {
      junctionWaiting = false;
      handleJunction();
    }
  } else {
    // the ultrasonic is ON only after L2 (jCount >= OBJ_AFTER_ROW)
    if (OBJ_ENABLE && jCount >= OBJ_AFTER_ROW && millis() >= objNotBefore &&
        millis() - lastPing >= PING_EVERY_MS) {
      lastPing = millis();
      unsigned int d = pingCm();
      if (DEBUG) debugDist(d);
      if (d <= OBJ_CM) objHits++; else objHits = 0;
      if (objHits >= 2) { objHits = 0; handleObject(); return; }
    }
    followLine(s);
    if (DEBUG) debugSensors(s);
  }
}
