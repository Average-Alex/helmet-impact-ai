// receiver.cpp - runs on the board that stays plugged into the laptop.
//
// - Broadcasts its clock 20 times a second so both sensor boards share one timeline.
// - Receives sample packets from both sensor boards over ESP-NOW.
// - Converts raw numbers to g and prints one line per sample over USB:
//     E,<ms>,<x_g>,<y_g>,<z_g>      outside sensor (shell)
//     I,<ms>,<x_g>,<y_g>,<z_g>      inside sensor (head)
//     #STATUS,<ext_hz>,<int_hz>,<ext_lost>,<int_lost>,<queue_drops>   once a second
//     #CONFLICT,<ext>,<int>   once a second; 1 = two boards both claim to be that sensor
// - Onboard LED: solid = both sensors streaming, blinking = something is missing.
//
// No sensor is wired to this board.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include "packets.h"

const int LED_PIN = 8;  // SuperMini onboard LED, on when the pin is LOW
const uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Packets arrive on the Wi-Fi task; they wait in this queue until loop() prints them.
struct RxItem {
  uint8_t mac[6];
  uint8_t len;
  uint8_t data[250];
};
QueueHandle_t rxQueue;
volatile uint32_t queueDrops = 0;

esp_timer_handle_t beaconTimer;
uint16_t beaconSeq = 0;

// Per-sensor bookkeeping
struct SensorStats {
  bool seen = false;
  uint16_t lastSeq = 0;
  uint32_t lostPackets = 0;
  uint32_t samplesThisSecond = 0;
  uint32_t hz = 0;
  uint8_t mac[6] = {0};       // which board sent the last packet
  uint32_t macChanges = 0;    // how often the sending board changed this second
};
SensorStats extStream, intStream;

void onReceive(RecvInfo info, const uint8_t* data, int len) {
  if (len < (int)sizeof(PacketHeader) || len > 250) return;
  RxItem item;
  memcpy(item.mac, senderMac(info), 6);
  item.len = len;
  memcpy(item.data, data, len);
  if (xQueueSend(rxQueue, &item, 0) != pdTRUE) queueDrops++;
}

void sendBeacon(void*) {
  BeaconPacket b;
  b.h = {PACKET_MAGIC, PKT_BEACON, 0, beaconSeq++};
  b.receiverTimeUs = esp_timer_get_time();
  esp_now_send(BROADCAST, (uint8_t*)&b, sizeof(b));
}

void trackSeq(SensorStats& st, uint16_t seq, const uint8_t* mac) {
  if (memcmp(st.mac, mac, 6) != 0) {  // a different board: its packet numbers are unrelated
    if (st.seen) st.macChanges++;
    memcpy(st.mac, mac, 6);
    st.seen = false;
  }
  if (st.seen) {
    uint16_t gap = (uint16_t)(seq - st.lastSeq - 1);
    if (gap > 0 && gap < 1000) st.lostPackets += gap;
  }
  st.seen = true;
  st.lastSeq = seq;
}

void handlePacket(const RxItem& item) {
  PacketHeader h;
  memcpy(&h, item.data, sizeof(h));
  if (h.magic != PACKET_MAGIC) return;

  static char out[1200];
  int n = 0;

  if ((h.type == PKT_EXT || h.type == PKT_INT) && item.len == sizeof(AccelPacket)) {
    bool outside = h.type == PKT_EXT;
    SensorStats& st = outside ? extStream : intStream;
    AccelPacket p;
    memcpy(&p, item.data, sizeof(p));
    trackSeq(st, h.seq, item.mac);
    for (int i = 0; i < SAMPLES_PER_PACKET; i++) {
      const AccelSample& s = p.s[i];
      n += snprintf(out + n, sizeof(out) - n, "%c,%lu,%.3f,%.3f,%.3f\n",
                    outside ? 'E' : 'I', (unsigned long)s.ms,
                    s.ax * G_PER_COUNT, s.ay * G_PER_COUNT, s.az * G_PER_COUNT);
    }
    st.samplesThisSecond += SAMPLES_PER_PACKET;
  }

  if (n > 0) Serial.write((const uint8_t*)out, n);
}

void setup() {
  Serial.setTxBufferSize(16384);  // room for bursts of data
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);    // off

  rxQueue = xQueueCreate(64, sizeof(RxItem));

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // boards are close together: low power = less heat
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("#ERROR ESP-NOW failed to start, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  // Send the clock beacon every 50 ms on its own timer, so it keeps going
  // even if the USB connection is busy.
  esp_timer_create_args_t args = {};
  args.callback = sendBeacon;
  args.name = "beacon";
  esp_timer_create(&args, &beaconTimer);
  esp_timer_start_periodic(beaconTimer, 50000);

  Serial.println("#HELLO helmet-receiver");
}

void loop() {
  RxItem item;
  while (xQueueReceive(rxQueue, &item, 0) == pdTRUE) handlePacket(item);

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 1000) {
    lastStatus = millis();
    extStream.hz = extStream.samplesThisSecond;
    intStream.hz = intStream.samplesThisSecond;
    extStream.samplesThisSecond = 0;
    intStream.samplesThisSecond = 0;
    Serial.printf("#STATUS,%lu,%lu,%lu,%lu,%lu\n",
                  (unsigned long)extStream.hz, (unsigned long)intStream.hz,
                  (unsigned long)extStream.lostPackets, (unsigned long)intStream.lostPackets,
                  (unsigned long)queueDrops);
    // One swap is just a replaced board; constant swapping means two boards have the same role.
    Serial.printf("#CONFLICT,%d,%d\n", extStream.macChanges > 2, intStream.macChanges > 2);
    extStream.macChanges = 0;
    intStream.macChanges = 0;
    Serial.printf("#TEMP,%.1f\n", temperatureRead());  // chip temperature in C
  }

  // LED: solid when both sensors are streaming, blinking otherwise.
  bool bothOk = extStream.hz > 0 && intStream.hz > 0;
  digitalWrite(LED_PIN, bothOk ? LOW : ((millis() / 250) % 2 ? LOW : HIGH));

  delay(1);
}
