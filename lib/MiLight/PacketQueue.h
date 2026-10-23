#pragma once

#include <memory>

#include <CircularBuffer.h>
#include <MiLightRadioConfig.h>
#include <MiLightRemoteConfig.h>
#include <BulbId.h>

// 20 was sized for the ESP8266's ~15KB of free heap. A single Home Assistant
// light-group call fans out ~4 packets per bulb, so a 20-bulb group produced
// ~76 packets and dropped ~56 of them. The ESP32 has ~200KB free; each entry
// costs ~100 bytes, so 128 entries is ~13KB.
#ifndef MILIGHT_MAX_QUEUED_PACKETS
#if defined(ESP32)
#define MILIGHT_MAX_QUEUED_PACKETS 128
#else
#define MILIGHT_MAX_QUEUED_PACKETS 20
#endif
#endif

struct QueuedPacket {
  uint8_t packet[MILIGHT_MAX_PACKET_LENGTH];
  const MiLightRemoteConfig* remoteConfig;
  size_t repeatsOverride;

  // Coalescing key: the bulb and the single absolute field this packet sets.
  // coalesceField < 0 means the packet must never be merged (relative
  // commands like brightness_up, pairing, night mode, mode changes, ...).
  BulbId bulbId;
  int8_t coalesceField;
};

class PacketQueue {
public:
  PacketQueue();

  void push(const uint8_t* packet, const MiLightRemoteConfig* remoteConfig, const size_t repeatsOverride);
  std::shared_ptr<QueuedPacket> pop();
  bool isEmpty() const;
  size_t size() const;
  size_t getDroppedPacketCount() const;
  size_t getCoalescedPacketCount() const;

private:
  size_t droppedPackets;
  size_t coalescedPackets;

  std::shared_ptr<QueuedPacket> checkoutPacket();
  std::shared_ptr<QueuedPacket> findCoalescable(const BulbId& bulbId, const MiLightRemoteConfig* remoteConfig, int8_t field);
  void checkinPacket(std::shared_ptr<QueuedPacket> packet);

  LinkedList<std::shared_ptr<QueuedPacket>> queue;
};
