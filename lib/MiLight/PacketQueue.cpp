#include <PacketQueue.h>
#include <GroupStateField.h>
#include <ArduinoJson.h>
#include <string.h>

namespace {
  // Only absolute "set X to value" fields are safe to merge: the newest packet
  // fully supersedes an older one for the same bulb. Order matters (index is
  // the stored key).
  const char* const COALESCABLE_FIELDS[] = {
    GroupStateFieldNames::STATE,
    GroupStateFieldNames::BRIGHTNESS,
    GroupStateFieldNames::HUE,
    GroupStateFieldNames::SATURATION,
    GroupStateFieldNames::COLOR_TEMP,
  };
  const size_t NUM_COALESCABLE_FIELDS = sizeof(COALESCABLE_FIELDS) / sizeof(COALESCABLE_FIELDS[0]);

  // Decode the outgoing packet (the same parse onPacketSentHandler already
  // runs on every sent packet) and return which coalescable field it sets.
  int8_t classifyPacket(const uint8_t* packet, const MiLightRemoteConfig* remoteConfig, BulbId& bulbId) {
    StaticJsonDocument<256> doc;
    JsonObject result = doc.to<JsonObject>();
    bulbId = remoteConfig->packetFormatter->parsePacket(packet, result);

    // Exactly one field, or it's something compound/unknown we leave alone.
    if (result.size() != 1) {
      return -1;
    }

    const char* key = result.begin()->key().c_str();
    for (size_t i = 0; i < NUM_COALESCABLE_FIELDS; ++i) {
      if (strcmp(key, COALESCABLE_FIELDS[i]) == 0) {
        return static_cast<int8_t>(i);
      }
    }
    return -1;
  }
}

PacketQueue::PacketQueue()
  : droppedPackets(0)
  , coalescedPackets(0)
{ }

void PacketQueue::push(const uint8_t* packet, const MiLightRemoteConfig* remoteConfig, const size_t repeatsOverride) {
  BulbId bulbId;
  int8_t field = classifyPacket(packet, remoteConfig, bulbId);

  std::shared_ptr<QueuedPacket> qp = nullptr;
  if (field >= 0) {
    qp = findCoalescable(bulbId, remoteConfig, field);
  }

  if (qp != nullptr) {
    // Replace in place: the bulb only needs the latest value, and keeping the
    // original slot preserves ordering relative to the bulb's other fields.
    ++coalescedPackets;
  } else {
    qp = checkoutPacket();
  }

  memcpy(qp->packet, packet, remoteConfig->packetFormatter->getPacketLength());
  qp->remoteConfig = remoteConfig;
  qp->repeatsOverride = repeatsOverride;
  qp->bulbId = bulbId;
  qp->coalesceField = field;
}

// Scan newest-to-oldest for a queued packet setting the same field on the same
// bulb. Stop at any packet that addresses the same remote's group 0 (or, when
// we're group 0, any of its groups): merging across that would reorder an
// "all groups" command relative to a per-group one and change the end state.
std::shared_ptr<QueuedPacket> PacketQueue::findCoalescable(const BulbId& bulbId, const MiLightRemoteConfig* remoteConfig, int8_t field) {
  for (size_t i = queue.size(); i > 0; --i) {
    std::shared_ptr<QueuedPacket> candidate = queue.get(i - 1);

    if (candidate->remoteConfig != remoteConfig
      || candidate->bulbId.deviceId != bulbId.deviceId
      || candidate->bulbId.deviceType != bulbId.deviceType) {
      continue;
    }

    if (candidate->bulbId.groupId == bulbId.groupId) {
      if (candidate->coalesceField == field) {
        return candidate;
      }
      continue;
    }

    if (candidate->bulbId.groupId == 0 || bulbId.groupId == 0) {
      return nullptr;
    }
  }
  return nullptr;
}

bool PacketQueue::isEmpty() const {
  return queue.size() == 0;
}

size_t PacketQueue::getDroppedPacketCount() const {
  return droppedPackets;
}

size_t PacketQueue::getCoalescedPacketCount() const {
  return coalescedPackets;
}

std::shared_ptr<QueuedPacket> PacketQueue::pop() {
  return queue.shift();
}

std::shared_ptr<QueuedPacket> PacketQueue::checkoutPacket() {
  if (queue.size() == MILIGHT_MAX_QUEUED_PACKETS) {
    ++droppedPackets;
    return queue.getLast();
  } else {
    std::shared_ptr<QueuedPacket> packet = std::make_shared<QueuedPacket>();
    queue.add(packet);
    return packet;
  }
}

void PacketQueue::checkinPacket(std::shared_ptr<QueuedPacket> packet) {
}

size_t PacketQueue::size() const {
  return queue.size();
}
