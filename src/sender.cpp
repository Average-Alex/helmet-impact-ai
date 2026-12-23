// sender.cpp - runs on BOTH sensor boards.
//
// Both boards carry the same sensor (ADXL375, +/-200 g), so a board can't tell by itself
// whether it is on the shell or on the head. The program you upload decides:
//   pio run -e sender_outside -t upload   -> the board on the SHELL
//   pio run -e sender_inside  -t upload   -> the board on the HEADFORM
// It then reads the sensor 1000 times a second and sends the readings
// wirelessly (ESP-NOW) to the receiver board.
//
// Wiring (same on both sensor boards):
//   Qwiic red    -> 3V3
//   Qwiic black  -> GND
//   Qwiic blue   -> GPIO 8 (SDA)
//   Qwiic yellow -> GPIO 9 (SCL)
// If the sensor board has no Qwiic plug, also connect CS -> 3V3 and SDO -> GND.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include "packets.h"

const int SDA_PIN = 8;
const int SCL_PIN = 9;

// ---------------- Sensor registers (from the datasheets) ----------------
// ADXL375
const uint8_t ADXL_DEVID       = 0x00;
const uint8_t ADXL_DEVID_VALUE = 0xE5;
const uint8_t ADXL_BW_RATE     = 0x2C;
const uint8_t ADXL_POWER_CTL   = 0x2D;
const uint8_t ADXL_DATA_FORMAT = 0x31;
const uint8_t ADXL_DATAX0      = 0x32;  // 6 bytes: X, Y, Z (low byte first)

// ---------------- State ----------------
// Which board this is - set by the build_flags in platformio.ini.
#if defined(SENSOR_OUTSIDE)
const uint8_t SENSOR_TYPE = PKT_EXT;
const char* const ROLE = "OUTSIDE (shell)";
#elif defined(SENSOR_INSIDE)
const uint8_t SENSOR_TYPE = PKT_INT;
const char* const ROLE = "INSIDE (head)";
#else
#error "Build with -e sender_outside or -e sender_inside"
#endif

uint8_t sensorAddr = 0;

// Clock sync: receiverTime = localTime + offsetUs
portMUX_TYPE syncLock = portMUX_INITIALIZER_UNLOCKED;
int64_t offsetUs = 0;
int64_t windowBest = INT64_MIN;
int windowCount = 0;
volatile bool synced = false;

uint8_t receiverMac[6];
volatile bool receiverFound = false;
bool peerAdded = false;

AccelPacket pkt;
uint8_t batchCount = 0;
uint16_t seq = 0;
uint32_t lastMs = 0;

volatile uint32_t sendFails = 0;
uint32_t packetsSent = 0;
uint32_t i2cErrors = 0;

// ---------------- I2C helpers ----------------
bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

int16_t toInt16(const uint8_t* b) {  // low byte first
  return (int16_t)(b[0] | (b[1] << 8));
}

// ---------------- Sensor setup ----------------
bool setupADXL375(uint8_t addr) {
  uint8_t id;
  if (!readRegs(addr, ADXL_DEVID, &id, 1)) return false;
  if (id != ADXL_DEVID_VALUE) {
    Serial.printf("[sender] Chip at 0x%02X reports ID 0x%02X (ADXL375 should be 0x%02X)\n",
                  addr, id, ADXL_DEVID_VALUE);
    return false;
  }
  bool ok = writeReg(addr, ADXL_POWER_CTL, 0x00)     // standby so settings can be changed
         && writeReg(addr, ADXL_BW_RATE, 0x0D)       // 800 readings/s, the most it supports over I2C
         && writeReg(addr, ADXL_DATA_FORMAT, 0x0B)   // the setting the ADXL375 requires
         && writeReg(addr, ADXL_POWER_CTL, 0x08);    // start measuring
  delay(50);
  return ok;
}

bool detectSensor() {
  const uint8_t addrs[] = {0x53, 0x1D};
  for (uint8_t a : addrs) {
    if (setupADXL375(a)) { sensorAddr = a; return true; }
  }
  return false;
}

// ---------------- ESP-NOW callbacks ----------------
// Called when a beacon arrives from the receiver.
void onReceive(RecvInfo info, const uint8_t* data, int len) {
  if (len != sizeof(BeaconPacket)) return;
  BeaconPacket b;
  memcpy(&b, data, sizeof(b));
  if (b.h.magic != PACKET_MAGIC || b.h.type != PKT_BEACON) return;

  // How far apart the two clocks are. Radio delay makes this slightly too small,
  // so over each half-second we keep the largest estimate (the least-delayed one).
  int64_t estimate = b.receiverTimeUs - esp_timer_get_time();

  portENTER_CRITICAL(&syncLock);
  bool bigJump = synced && llabs(estimate - offsetUs) > 100000;  // receiver was restarted
  if (!synced || bigJump) {
    offsetUs = estimate;
    windowBest = INT64_MIN;
    windowCount = 0;
  }
  if (estimate > windowBest) windowBest = estimate;
  if (++windowCount >= 10) {
    offsetUs = windowBest;
    windowBest = INT64_MIN;
    windowCount = 0;
  }
  portEXIT_CRITICAL(&syncLock);

  if (!receiverFound) {
    memcpy(receiverMac, senderMac(info), 6);
    receiverFound = true;
  }
  synced = true;
}

void onSent(SentInfo, esp_now_send_status_t status) {
  if (status != ESP_NOW_SEND_SUCCESS) sendFails++;
}

int64_t receiverTimeUs() {
  portENTER_CRITICAL(&syncLock);
  int64_t off = offsetUs;
  portEXIT_CRITICAL(&syncLock);
  return esp_timer_get_time() + off;
}

// ---------------- Setup ----------------
void setup() {
  Serial.setTxTimeoutMs(0);  // never wait on USB; this board usually runs on battery
  Serial.begin(115200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);  // fast I2C so each reading takes well under 1 ms

  while (!detectSensor()) {
    Serial.printf("[sender] %s: no ADXL375 found - check wiring. Retrying...\n", ROLE);
    delay(1000);
  }
  Serial.printf("[sender] %s: found ADXL375 at 0x%02X, range +/-200 g\n", ROLE, sensorAddr);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // boards are close together: low power = less heat
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[sender] ESP-NOW failed to start. Restarting...");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onReceive);
  esp_now_register_send_cb(onSent);

  pkt.h = {PACKET_MAGIC, SENSOR_TYPE, SAMPLES_PER_PACKET, 0};
  Serial.println("[sender] Waiting for receiver...");
}

// ---------------- Main loop ----------------
void sendBatch() {
  pkt.h.seq = seq++;
  esp_err_t r = esp_now_send(receiverMac, (uint8_t*)&pkt, sizeof(pkt));
  if (r == ESP_OK) packetsSent++; else sendFails++;
  batchCount = 0;
}

void takeSample(uint32_t ms) {
  uint8_t b[6];
  if (!readRegs(sensorAddr, ADXL_DATAX0, b, 6)) { i2cErrors++; return; }
  AccelSample& s = pkt.s[batchCount];
  s.ms = ms;
  s.ax = toInt16(b); s.ay = toInt16(b + 2); s.az = toInt16(b + 4);
  if (++batchCount >= SAMPLES_PER_PACKET) sendBatch();
}

void printStatus() {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 2000) return;
  lastPrint = millis();
  Serial.printf("[sender] %s | receiver: %s | packets sent: %lu | send fails: %lu | I2C errors: %lu | chip %.0f C\n",
                ROLE,
                peerAdded ? "connected" : "searching",
                (unsigned long)packetsSent, (unsigned long)sendFails, (unsigned long)i2cErrors,
                temperatureRead());
}

void loop() {
  printStatus();

  // First beacon tells us the receiver's address; register it once.
  if (receiverFound && !peerAdded) {
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, receiverMac, 6);
    peer.channel = WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    peerAdded = (esp_now_add_peer(&peer) == ESP_OK);
  }
  if (!synced || !peerAdded) return;

  // Take exactly one reading each time the receiver's clock ticks to a new millisecond.
  // Both sensor boards do this, so their rows line up on the same timestamps.
  uint32_t ms = (uint32_t)(receiverTimeUs() / 1000);
  if (ms == lastMs) return;
  if ((int32_t)(ms - lastMs) < 0) {          // clock nudged backwards slightly
    if (lastMs - ms > 1000) lastMs = ms - 1; // big jump = receiver restarted
    else return;
  }
  lastMs = ms;
  takeSample(ms);
}
