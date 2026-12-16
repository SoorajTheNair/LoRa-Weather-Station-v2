
#include <Arduino.h>

const int HALL_PIN = 2;
const unsigned long DEBOUNCE_MS = 5;

unsigned long pulseCount = 0;
unsigned long lastChangeMs = 0;
unsigned long lastReportMs = 0;

int rawState;
int stableState;

void setup() {
  Serial.begin(115200);
  pinMode(HALL_PIN, INPUT_PULLUP);

  rawState = digitalRead(HALL_PIN);
  stableState = rawState;

  lastChangeMs = millis();
  lastReportMs = millis();

  Serial.println("A3144 stable pulse counter");
  Serial.println("Time(s)\tState\tTotal pulses");
}

void loop() {
  unsigned long now = millis();
  int reading = digitalRead(HALL_PIN);

  // Detect a possible state change
  if (reading != rawState) {
    rawState = reading;
    lastChangeMs = now;
  }

  // Accept the transition only after it remains stable
  if (rawState != stableState &&
      (unsigned long)(now - lastChangeMs) >= DEBOUNCE_MS) {

    int previousState = stableState;
    stableState = rawState;

    // Count one activation: HIGH -> LOW
    if (previousState == HIGH && stableState == LOW) {
      pulseCount++;
    }
  }

  // Report once per second
  if ((unsigned long)(now - lastReportMs) >= 1000) {
    lastReportMs = now;

    Serial.print(now / 1000.0, 1);
    Serial.print('\t');
    Serial.print(stableState);
    Serial.print('\t');
    Serial.println(pulseCount);
  }
}
