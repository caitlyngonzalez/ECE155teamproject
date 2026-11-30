// torque_packet.h -- the BLE message the crank torque node (Juan, XIAO ESP32-C3)
// sends to the main ESP32 (Gladys). Pure C++, no Arduino code.
//
// KEEP THIS FILE IDENTICAL in ebike_firmware/ and crank_node_test/.
// If you change the format, bump TORQUE_PACKET_VERSION on both sides.
//
// 8 bytes, little-endian, sent as a BLE notification at 20 Hz:
//   byte 0-1  uint16  seq          counts up by 1 every packet (wraps at 65535)
//   byte 2-3  int16   torque_cNm   crank torque in 0.01 N*m   (1234 = 12.34 N*m)
//   byte 4-5  uint16  cadence_drpm cadence in 0.1 rpm          (650  = 65.0 rpm)
//   byte 6    uint8   flags        bit0 = sensor OK / calibrated, bit1 = battery low
//   byte 7    uint8   version      TORQUE_PACKET_VERSION
#pragma once
#include <stdint.h>

#define TORQUE_SERVICE_UUID "6e1f0001-7c3a-4b8e-9d2a-ec155b1ce001"
#define TORQUE_CHAR_UUID    "6e1f0002-7c3a-4b8e-9d2a-ec155b1ce001"

const uint8_t TORQUE_PACKET_VERSION = 1;
const int TORQUE_PACKET_LEN = 8;
const uint8_t TORQUE_FLAG_OK = 0x01;
const uint8_t TORQUE_FLAG_BATT_LOW = 0x02;

struct TorquePacket {
  uint16_t seq;
  float torqueNm;
  float cadenceRpm;
  uint8_t flags;
};

inline int16_t tp_clamp16(float x) {
  return x > 32767.0f ? 32767 : (x < -32768.0f ? -32768 : (int16_t)(x < 0 ? x - 0.5f : x + 0.5f));
}

// Crank node side: fill buf[8] from a packet.
inline void encodeTorquePacket(const TorquePacket& p, uint8_t* buf) {
  int16_t t = tp_clamp16(p.torqueNm * 100.0f);
  float c = p.cadenceRpm * 10.0f;
  uint16_t cad = c <= 0 ? 0 : (c >= 65535.0f ? 65535 : (uint16_t)(c + 0.5f));
  buf[0] = p.seq & 0xFF;          buf[1] = p.seq >> 8;
  buf[2] = (uint16_t)t & 0xFF;    buf[3] = (uint16_t)t >> 8;
  buf[4] = cad & 0xFF;            buf[5] = cad >> 8;
  buf[6] = p.flags;
  buf[7] = TORQUE_PACKET_VERSION;
}

// Main ESP32 side: returns false if the message is the wrong size or version.
inline bool decodeTorquePacket(const uint8_t* buf, int len, TorquePacket& out) {
  if (len != TORQUE_PACKET_LEN || buf[7] != TORQUE_PACKET_VERSION) return false;
  out.seq = (uint16_t)(buf[0] | (buf[1] << 8));
  out.torqueNm = (int16_t)(uint16_t)(buf[2] | (buf[3] << 8)) / 100.0f;
  out.cadenceRpm = (uint16_t)(buf[4] | (buf[5] << 8)) / 10.0f;
  out.flags = buf[6];
  return true;
}
