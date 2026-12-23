// I2C scanner for the helmet impact sensor
// Board:  ESP32-C3 SuperMini
// Wiring: SDA -> GPIO 8, SCL -> GPIO 9, 3V3, GND

#include <Arduino.h>
#include <Wire.h>

const int SDA_PIN = 8;
const int SCL_PIN = 9;
const unsigned long SCAN_INTERVAL_MS = 3000;

// Returns a friendly name for addresses we expect to see.
const char* deviceName(uint8_t address) {
  if (address == 0x1E || address == 0x1F) return "KX134 (the OLD 64 g sensor)";
  if (address == 0x53 || address == 0x1D) return "ADXL375";
  if (address == 0x6A || address == 0x6B) return "LSM6DSO (the OLD inside sensor)";
  return "unknown device";
}

void setup() {
  Serial.begin(115200);

  // The USB serial port only exists once the PC connects to it.
  // Wait up to 3 seconds so the first lines aren't lost.
  unsigned long start = millis();
  while (!Serial && millis() - start < 3000) {
    delay(10);
  }

  Wire.begin(SDA_PIN, SCL_PIN);

  Serial.println();
  Serial.println("Helmet impact sensor - I2C scanner");
  Serial.println("SDA = GPIO 8, SCL = GPIO 9");
}

void loop() {
  Serial.println();
  Serial.println("Scanning...");

  int found = 0;

  for (uint8_t address = 0x01; address <= 0x7F; address++) {
    Wire.beginTransmission(address);
    uint8_t result = Wire.endTransmission();

    if (result == 0) {
      Serial.printf("  Found device at 0x%02X  (%s)\n", address, deviceName(address));
      found++;
    }
  }

  if (found == 0) {
    Serial.println("  No I2C devices found. Check the wiring.");
  } else {
    Serial.printf("Done. %d device(s) found.\n", found);
  }

  delay(SCAN_INTERVAL_MS);
}
