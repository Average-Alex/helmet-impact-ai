// sender.cpp - runs on BOTH sensor boards.
//
// At power-on it looks for a sensor on the I2C wires:
//   KX134                found -> acts as the EXTERNAL sensor (+/-64 g, acceleration only)
//   LSM6DSO / ISM330DHCX found -> acts as the INTERNAL sensor (+/-16 g + gyroscope +/-2000 deg/s)
// (Your internal board turned out to be an LSM6DSO: same family, chip ID 0x6C.
//  Both chips use the same registers for everything this program does.)
// It then reads the sensor 1000 times a second and sends the readings
// wirelessly (ESP-NOW) to the receiver board.
//
// Wiring (same on both sensor boards):
//   Qwiic red    -> 3V3
//   Qwiic black  -> GND
//   Qwiic blue   -> GPIO 8 (SDA)
//   Qwiic yellow -> GPIO 9 (SCL)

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
// KX134
const uint8_t KX_WHO_AM_I       = 0x13;
const uint8_t KX_WHO_AM_I_VALUE = 0x46;
const uint8_t KX_XOUT_L         = 0x08;  // 6 bytes: X, Y, Z (low byte first)
const uint8_t KX_CNTL1          = 0x1B;
const uint8_t KX_ODCNTL         = 0x21;

// LSM6DSO / ISM330DHCX (ST "LSM6" family - same register layout)
const uint8_t ISM_WHO_AM_I       = 0x0F;
const uint8_t LSM6DSO_ID         = 0x6C;
const uint8_t ISM330DHCX_ID      = 0x6B;
const uint8_t ISM_CTRL1_XL       = 0x10;  // accelerometer settings
const uint8_t ISM_CTRL2_G        = 0x11;  // gyroscope settings
const uint8_t ISM_CTRL3_C        = 0x12;  // general settings
const uint8_t ISM_OUTX_L_G       = 0x22;  // 12 bytes: gyro X,Y,Z then accel X,Y,Z

// ---------------- State ----------------
uint8_t sensorType = 0;  // PKT_EXT or PKT_INT once a sensor is found
uint8_t sensorAddr = 0;
const char* internalChipName = "";

// Clock sync: receiverTime = localTime + offsetUs
portMUX_TYPE syncLock = portMUX_INITIALIZER_UNLOCKED;
int64_t offsetUs = 0;
int64_t windowBest = INT64_MIN;
int windowCount = 0;
volatile bool synced = false;

uint8_t receiverMac[6];
volatile bool receiverFound = false;
bool peerAdded = false;

ExtPacket extPkt;
IntPacket intPkt;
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
bool setupKX134(uint8_t addr) {
  uint8_t id;
  if (!readRegs(addr, KX_WHO_AM_I, &id, 1)) return false;
  if (id != KX_WHO_AM_I_VALUE) {
    Serial.printf("[sender] Chip at 0x%02X reports ID 0x%02X (KX134 should be 0x%02X)\n",
                  addr, id, KX_WHO_AM_I_VALUE);
    return false;
  }
  writeReg(addr, KX_CNTL1, 0x00);   // standby so settings can be changed
  writeReg(addr, KX_ODCNTL, 0x4B);  // 1600 readings/s, filter at 800 Hz (keeps sharp peaks)
  writeReg(addr, KX_CNTL1, 0xD8);   // run, high-resolution, +/-64 g range
  delay(50);
  return true;
}

bool setupISM330(uint8_t addr) {
  uint8_t id;
  if (!readRegs(addr, ISM_WHO_AM_I, &id, 1)) return false;
  if (id != LSM6DSO_ID && id != ISM330DHCX_ID) {
    Serial.printf("[sender] Chip at 0x%02X reports ID 0x%02X (expected 0x6C LSM6DSO or 0x6B ISM330DHCX)\n",
                  addr, id);
    return false;
  }
  internalChipName = (id == LSM6DSO_ID) ? "LSM6DSO" : "ISM330DHCX";
  writeReg(addr, ISM_CTRL3_C, 0x01);  // software reset
  delay(20);
  writeReg(addr, ISM_CTRL3_C, 0x44);  // keep each reading's bytes together, auto-advance registers
  writeReg(addr, ISM_CTRL1_XL, 0x84); // accel: 1660 readings/s, +/-16 g
  writeReg(addr, ISM_CTRL2_G, 0x8C);  // gyro:  1660 readings/s, +/-2000 deg/s (LSM6DSO's maximum)
  delay(50);
  return true;
}

bool detectSensor() {
  const uint8_t kxAddrs[]  = {0x1F, 0x1E};
  const uint8_t ismAddrs[] = {0x6B, 0x6A};
  for (uint8_t a : kxAddrs) {
    if (setupKX134(a)) { sensorType = PKT_EXT; sensorAddr = a; return true; }
  }
  for (uint8_t a : ismAddrs) {
    if (setupISM330(a)) { sensorType = PKT_INT; sensorAddr = a; return true; }
  }
  return false;
}

// ---------------- ESP-NOW callbacks ----------------
// Called when a beacon arrives from the receiver.
void onReceive(const uint8_t* mac, const uint8_t* data, int len) {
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
    memcpy(receiverMac, mac, 6);
    receiverFound = true;
  }
  synced = true;
}

void onSent(const uint8_t* mac, esp_now_send_status_t status) {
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
    Serial.println("[sender] No KX134 or LSM6DSO found - check wiring. Retrying...");
    delay(1000);
  }
  Serial.printf("[sender] Found %s at 0x%02X\n",
                sensorType == PKT_EXT ? "KX134 (EXTERNAL)" : internalChipName, sensorAddr);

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

  extPkt.h = {PACKET_MAGIC, PKT_EXT, EXT_PER_PACKET, 0};
  intPkt.h = {PACKET_MAGIC, PKT_INT, INT_PER_PACKET, 0};
  Serial.println("[sender] Waiting for receiver...");
}

// ---------------- Main loop ----------------
void sendBatch() {
  esp_err_t r;
  if (sensorType == PKT_EXT) {
    extPkt.h.seq = seq++;
    r = esp_now_send(receiverMac, (uint8_t*)&extPkt, sizeof(extPkt));
  } else {
    intPkt.h.seq = seq++;
    r = esp_now_send(receiverMac, (uint8_t*)&intPkt, sizeof(intPkt));
  }
  if (r == ESP_OK) packetsSent++; else sendFails++;
  batchCount = 0;
}

void takeSample(uint32_t ms) {
  if (sensorType == PKT_EXT) {
    uint8_t b[6];
    if (!readRegs(sensorAddr, KX_XOUT_L, b, 6)) { i2cErrors++; return; }
    ExtSample& s = extPkt.s[batchCount];
    s.ms = ms;
    s.ax = toInt16(b); s.ay = toInt16(b + 2); s.az = toInt16(b + 4);
    if (++batchCount >= EXT_PER_PACKET) sendBatch();
  } else {
    uint8_t b[12];
    if (!readRegs(sensorAddr, ISM_OUTX_L_G, b, 12)) { i2cErrors++; return; }
    IntSample& s = intPkt.s[batchCount];
    s.ms = ms;
    s.gx = toInt16(b);     s.gy = toInt16(b + 2); s.gz = toInt16(b + 4);
    s.ax = toInt16(b + 6); s.ay = toInt16(b + 8); s.az = toInt16(b + 10);
    if (++batchCount >= INT_PER_PACKET) sendBatch();
  }
}

void printStatus() {
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < 2000) return;
  lastPrint = millis();
  Serial.printf("[sender] %s | receiver: %s | packets sent: %lu | send fails: %lu | I2C errors: %lu | chip %.0f C\n",
                sensorType == PKT_EXT ? "KX134 external" : internalChipName,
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
