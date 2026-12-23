// packets.h - the "language" the three boards use to talk over ESP-NOW.
// Shared by sender.cpp and receiver.cpp so both sides always agree.
#pragma once
#include <stdint.h>
#include <esp_idf_version.h>
#include <esp_now.h>

// Newer ESP32 toolchains pass different arguments to the ESP-NOW callbacks.
// These names make the same code build on old and new versions.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
typedef const esp_now_recv_info_t* RecvInfo;
inline const uint8_t* senderMac(RecvInfo info) { return info->src_addr; }
#else
typedef const uint8_t* RecvInfo;
inline const uint8_t* senderMac(RecvInfo info) { return info; }
#endif
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
typedef const wifi_tx_info_t* SentInfo;
#else
typedef const uint8_t* SentInfo;
#endif

// All boards must use the same Wi-Fi channel.
const uint8_t WIFI_CHANNEL = 1;

// Every packet starts with this number, so stray Wi-Fi traffic is ignored. It was changed when the
// sensors became ADXL375s: a board still running the KX134 program is ignored instead of being
// converted to g with the wrong scale. Change it again if the sensors ever change.
const uint16_t PACKET_MAGIC = 0x4D49;

// What kind of packet it is.
enum PacketType : uint8_t {
  PKT_BEACON = 1,  // receiver -> senders: "here is my clock"
  PKT_EXT    = 2,  // samples from the OUTSIDE sensor (on the shell)
  PKT_INT    = 3,  // samples from the INSIDE sensor (on the headform)
};

struct __attribute__((packed)) PacketHeader {
  uint16_t magic;  // always PACKET_MAGIC
  uint8_t  type;   // a PacketType
  uint8_t  count;  // how many samples follow
  uint16_t seq;    // counts up by 1 each packet, so lost packets can be spotted
};

// Receiver's clock, broadcast 20 times a second so the senders can line up their timestamps.
struct __attribute__((packed)) BeaconPacket {
  PacketHeader h;
  int64_t receiverTimeUs;
};

// One reading from an ADXL375: time + raw X/Y/Z acceleration. Both helmet boards send these;
// the packet type (PKT_EXT or PKT_INT) says which board it came from.
struct __attribute__((packed)) AccelSample {
  uint32_t ms;              // receiver time in milliseconds
  int16_t  ax, ay, az;      // raw sensor counts
};

// Samples are sent in batches (an ESP-NOW packet can hold up to 250 bytes).
const int SAMPLES_PER_PACKET = 20;   // 6 + 20*10 = 206 bytes

struct __attribute__((packed)) AccelPacket {
  PacketHeader h;
  AccelSample s[SAMPLES_PER_PACKET];
};

// Conversion from raw counts to g.
const float G_PER_COUNT = 0.049f;  // ADXL375 (fixed +/-200 g range) -> 49 mg per count
