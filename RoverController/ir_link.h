#pragma once
#include <Wire.h>

namespace ir {
constexpr uint8_t ADDRESS = 0x32;
enum Side : uint8_t { LOST, LEFT_ONLY, RIGHT_ONLY, BOTH, OFFLINE };

inline Side read(uint8_t& heartbeat) {
  Wire.clearWireTimeoutFlag();
  if (Wire.requestFrom(ADDRESS, uint8_t(2), uint8_t(true)) != 2 ||
      Wire.getWireTimeoutFlag()) return OFFLINE;
  uint8_t value = Wire.read();
  if (Wire.read() != uint8_t(~value)) return OFFLINE;
  heartbeat = value >> 2;
  return Side(value & 3);
}

class Follow {
  uint32_t started = 0, changed = 0, polled = 0, limit = 0;
  uint8_t previous = 0;
  bool live = false;
 public:
  bool active = false;
  Side side = LOST;

  void start(uint32_t now, uint32_t duration) {
    side = read(previous);
    active = side != OFFLINE && side != LOST;
    live = false;
    started = changed = polled = now;
    limit = duration;
  }

  // True means the caller must refresh motor commands or return to neutral.
  bool update(uint32_t now) {
    if (!active) return false;
    if (uint32_t(now - started) >= limit || uint32_t(now - changed) >= 80) {
      active = false;
      return true;
    }
    if (uint32_t(now - polled) < 20) return false;
    polled = now;
    uint8_t counter = 0;
    side = read(counter);
    if (side == OFFLINE || side == LOST) {
      active = false;
      return true;
    }
    if (counter != previous) {
      changed = now;
      previous = counter;
      live = true;
    }
    return live;
  }
};
}
