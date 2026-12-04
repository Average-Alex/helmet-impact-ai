// packets.h - the "language" the three boards use to talk over ESP-NOW.
// Shared by sender.cpp and receiver.cpp so both sides always agree.
#pragma once
#include <stdint.h>

// All boards must use the same Wi-Fi channel.
const uint8_t WIFI_CHANNEL = 1;

// Every packet starts with this number, so stray Wi-Fi traffic is ignored.
const uint16_t PACKET_MAGIC = 0x4D48;

// What kind of packet it is.
enum PacketType : uint8_t {
  PKT_BEACON = 1,  // receiver -> senders: "here is my clock"
  PKT_EXT    = 2,  // external sensor (KX134) samples
  PKT_INT    = 3,  // internal sensor (LSM6DSO) samples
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

// One reading from the KX134: time + raw X/Y/Z acceleration.
struct __attribute__((packed)) ExtSample {
  uint32_t ms;              // receiver time in milliseconds
  int16_t  ax, ay, az;      // raw sensor counts
};

// One reading from the LSM6DSO (internal): time + raw acceleration + raw rotation.
struct __attribute__((packed)) IntSample {
  uint32_t ms;
  int16_t  ax, ay, az;      // acceleration counts
  int16_t  gx, gy, gz;      // gyroscope counts
};

// Samples are sent in batches (an ESP-NOW packet can hold up to 250 bytes).
const int EXT_PER_PACKET = 20;   // 6 + 20*10 = 206 bytes
const int INT_PER_PACKET = 12;   // 6 + 12*16 = 198 bytes

struct __attribute__((packed)) ExtPacket {
  PacketHeader h;
  ExtSample s[EXT_PER_PACKET];
};

struct __attribute__((packed)) IntPacket {
  PacketHeader h;
  IntSample s[INT_PER_PACKET];
};

// Conversions from raw counts to real units (from the datasheets).
const float EXT_G_PER_COUNT   = 64.0f / 32768.0f;  // KX134 at +/-64 g  -> 512 counts per g
const float INT_G_PER_COUNT   = 0.000488f;         // LSM6DSO at +/-16 g -> 0.488 mg per count
const float INT_DPS_PER_COUNT = 0.070f;            // LSM6DSO at +/-2000 deg/s -> 70 mdps per count
