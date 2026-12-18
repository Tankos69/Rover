#pragma once
#include <stdint.h>

// Validate the demodulated LOW widths and falling-edge intervals on each side.
class Receiver {
  bool low = false, locked = false, candidate = false;
  uint8_t pulses = 0;
  uint32_t start = 0, lastFrame = 0;

 public:
  bool sample(bool active, uint32_t now) {
    if (uint32_t(now - lastFrame) > 60000) locked = candidate = false;
    if (uint32_t(now - start) > 4000) pulses = 0;
    if (active && !low) {
      uint32_t interval = now - start;
      if ((pulses == 1 && interval >= 1600 && interval <= 2400) ||
          (pulses == 2 && interval >= 2600 && interval <= 3400)) {
        ++pulses;
      } else {
        pulses = 1;
      }
      start = now;
    } else if (!active && low) {
      uint32_t width = now - start;
      if (width < 200 || width > 850) pulses = 0;
      if (pulses == 3) {
        uint32_t period = now - lastFrame;
        if (candidate && period >= 18500 && period <= 21500) locked = true;
        else locked = false;
        lastFrame = now;
        candidate = true;
        pulses = 0;
      }
    }
    low = active;
    return locked;
  }
};

enum Bearing { LOST, LEFT_ONLY, RIGHT_ONLY, BOTH };
inline Bearing bearing(bool left, bool right) {
  return left ? (right ? BOTH : LEFT_ONLY) : (right ? RIGHT_ONLY : LOST);
}

class Follow {
  bool armed = false;
  uint32_t since = 0;
 public:
  void arm(uint32_t now) { armed = true; since = now; }
  void stop() { armed = false; }
  bool update(Bearing side, uint32_t now) {
    if (side == LOST || uint32_t(now - since) >= 5000) stop();
    return armed;
  }
};
