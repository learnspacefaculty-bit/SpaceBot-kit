// 01 Line sensor test (Maker Line)
// Prints S1 to S5 five times a second. 0 = yellow line (bright), 1 = black mat.
// Open the Serial Monitor at 115200 baud.
//
// Check 1: slide a strip of yellow under each sensor. Its digit changes from 1 to 0.
// Check 2: slide the strip from the left side of the rover to the right side.
//          The first digit that changes tells you which sensor is on the left.
const uint8_t LINE_PINS[5] = {2, 4, 5, 8, 11};   // S1 S2 S3 S4 S5

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 5; i++) pinMode(LINE_PINS[i], INPUT);
  Serial.println(F("Line sensor test: S1 S2 S3 S4 S5"));
}

void loop() {
  for (uint8_t i = 0; i < 5; i++) Serial.print(digitalRead(LINE_PINS[i]) == HIGH ? 1 : 0);
  Serial.println();
  delay(200);
}
