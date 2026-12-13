const int RED_PIN = 3;

void setup() {
  pinMode(RED_PIN, OUTPUT);
}

void loop() {
  digitalWrite(RED_PIN, HIGH);
  delay(1000);
  digitalWrite(RED_PIN, LOW);
  delay(1000);
}
