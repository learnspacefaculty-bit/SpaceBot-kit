// 03 Ultrasonic test (distance sensor)
// Prints the distance in cm three times a second. Open the Serial Monitor at 115200 baud.
// Hold a flat object (a book works well) in front of the sensor and compare with a ruler.
//
//   Trig -> D6     Echo -> D7     VCC -> 5V     GND -> GND
const uint8_t TRIG_PIN = 6, ECHO_PIN = 7;
const unsigned int OBJ_CM = 6;     // the mission stops the rover at this distance or closer

unsigned int pingCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);       // a 10 microsecond pulse starts one measurement
  digitalWrite(TRIG_PIN, LOW);
  unsigned long t = pulseIn(ECHO_PIN, HIGH, 4000UL);         // time of the echo, in microseconds
  if (t == 0) return 999;                                    // no echo: nothing in range
  return (unsigned int)(t / 58);                             // 58 microseconds of echo = 1 cm
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  Serial.println(F("Ultrasonic test: distance in cm (999 = nothing in range)"));
}

void loop() {
  unsigned int d = pingCm();
  Serial.print(d);
  Serial.print(F(" cm"));
  if (d <= OBJ_CM) Serial.print(F("   object in mission range"));
  Serial.println();
  delay(300);
}
