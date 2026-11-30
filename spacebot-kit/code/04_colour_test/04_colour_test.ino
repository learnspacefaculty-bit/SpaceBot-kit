// 04 Colour sensor test (TCS3200)
// Prints the red, green and blue numbers and the closest colour. Open the Serial Monitor at 115200 baud.
// A LOWER number means MORE of that colour reaches the sensor.
//
// Hold the sensor at the height it has on the rover. Place the yellow, red and green objects one at a time
// under it and write the three numbers on your worksheet. Then copy them into the REFS table of the mission sketch.
//
//   S0 -> D13 (held high)   S1 -> D6   S2 -> D12   S3 -> A1   OUT -> A2   VCC -> 5V   GND -> GND
const uint8_t CS_S0 = 13, CS_S2 = 12, CS_S3 = A1, CS_OUT = A2;

struct Ref { int r, g, b; char name; };
const Ref REFS[] = {
  {  81, 103, 134, 'Y' },    // yellow    (replace with your own numbers)
  { 111, 213, 162, 'R' },    // red
  { 255, 162, 169, 'G' },    // green
  { 425, 400, 315, 'N' },    // nothing under the sensor
};
const uint8_t NUM_REFS = sizeof(REFS) / sizeof(REFS[0]);

int readColour(uint8_t which) {          // 0 = red filter, 1 = green filter, 2 = blue filter
  if (which == 0)      { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, LOW);  }
  else if (which == 1) { digitalWrite(CS_S2, HIGH); digitalWrite(CS_S3, HIGH); }
  else                 { digitalWrite(CS_S2, LOW);  digitalWrite(CS_S3, HIGH); }
  return (int)pulseIn(CS_OUT, LOW, 30000UL);          // pulse width in microseconds
}

void setup() {
  Serial.begin(115200);
  pinMode(CS_S0, OUTPUT); digitalWrite(CS_S0, HIGH);  // S0 high with S1 low gives the 20% output scale
  pinMode(CS_S2, OUTPUT); pinMode(CS_S3, OUTPUT); pinMode(CS_OUT, INPUT);
  Serial.println(F("Colour test: R G B -> closest colour (Y yellow, R red, G green, N nothing)"));
}

void loop() {
  int r = readColour(0), g = readColour(1), b = readColour(2);
  long best = 2147483647L; char name = 'N';
  if (r != 0 && g != 0 && b != 0) {
    for (uint8_t i = 0; i < NUM_REFS; i++) {
      long d = labs((long)r - REFS[i].r) + labs((long)g - REFS[i].g) + labs((long)b - REFS[i].b);
      if (d < best) { best = d; name = REFS[i].name; }
    }
  }
  Serial.print(r); Serial.print(' '); Serial.print(g); Serial.print(' '); Serial.print(b);
  Serial.print(F(" -> ")); Serial.println(name);
  delay(500);
}
