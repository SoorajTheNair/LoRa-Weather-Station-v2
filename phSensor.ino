
#include <Arduino.h>

// ESP32 analog input
#define PH_PIN 34

// pH calibration (your original value)
float calibration_value = 21.34 +0.05 ;
float ph_act = 0.0;

int buffer_arr[10];
int temp;
unsigned long avgval;

void setup() {
  Serial.begin(9600);

  analogReadResolution(12);
  analogSetPinAttenuation(PH_PIN, ADC_11db);
  pinMode(PH_PIN, INPUT);

  Serial.println("ESP32 pH Sensor Started");
}

void loop() {
  // Read 10 samples
  for (int i = 0; i < 10; i++) {
    buffer_arr[i] = analogRead(PH_PIN);
    delay(30);
  }

  // Sort samples
  for (int i = 0; i < 9; i++) {
    for (int j = i + 1; j < 10; j++) {
      if (buffer_arr[i] > buffer_arr[j]) {
        temp = buffer_arr[i];
        buffer_arr[i] = buffer_arr[j];
        buffer_arr[j] = temp;
      }
    }
  }

  // Average the middle 6 samples
  avgval = 0;

  for (int i = 2; i < 8; i++) {
    avgval += buffer_arr[i];
  }

  float avgADC = avgval / 6.0;

  // Approximate ESP32 input voltage
  float voltage = avgADC * 3.3 / 4095.0;

  // Original calibration equation
  ph_act = -5.70 * voltage + calibration_value;

  // Print results
  Serial.print("ADC: ");
  Serial.print(avgADC, 1);

  Serial.print(" | Voltage: ");
  Serial.print(voltage, 3);
  Serial.print(" V");

  Serial.print(" | pH: ");
  Serial.println(ph_act, 2);

  delay(500);
}
