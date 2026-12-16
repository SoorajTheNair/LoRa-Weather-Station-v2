#include <Arduino.h>

#define RAIN_GAUGE_PIN 4
#define LED_PIN 2              // ESP32 onboard LED (GPIO 2)

// Standard calibration: 0.2 mm of rain per tip
const float BUCKET_MM_PER_TIP = 0.2;

volatile uint32_t totalTips = 0;
volatile unsigned long lastTipTime = 0;
volatile bool bucketTipped = false;

const unsigned long TIP_LOCKOUT_MS = 200;

void IRAM_ATTR rainISR() {
  unsigned long now = millis();

  // Count only one tip within the lockout period
  if (now - lastTipTime > TIP_LOCKOUT_MS) {
    totalTips++;
    lastTipTime = now;
    bucketTipped = true;
  }
}

void setup() {
  Serial.begin(115200);

  // Reed switch:
  // 3.3V -> Reed Switch -> GPIO 4
  pinMode(RAIN_GAUGE_PIN, INPUT_PULLDOWN);

  // Onboard LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // Detect magnet/reed switch closing
  attachInterrupt(
    digitalPinToInterrupt(RAIN_GAUGE_PIN),
    rainISR,
    RISING
  );

  Serial.println("Tipping Bucket Rain Gauge Initialized.");
}

void loop() {

  // -------------------------------
  // LED follows magnet detection
  // -------------------------------
  if (digitalRead(RAIN_GAUGE_PIN) == HIGH) {
    digitalWrite(LED_PIN, HIGH);   // Magnet detected
  } else {
    digitalWrite(LED_PIN, LOW);    // Magnet not detected
  }

  // -------------------------------
  // Process bucket tip
  // -------------------------------
  if (bucketTipped) {
    noInterrupts();
    uint32_t count = totalTips;
    bucketTipped = false;
    interrupts();

    float totalRainfall = count * BUCKET_MM_PER_TIP;

    Serial.print("Tip Detected! Total Tips: ");
    Serial.print(count);
    Serial.print(" | Total Rainfall: ");
    Serial.print(totalRainfall, 2);
    Serial.println(" mm");
  }
}