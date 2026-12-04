#ifndef PROXIMITYPILOT_H_INCLUDED
#define PROXIMITYPILOT_H_INCLUDED

#include <stdint.h>

enum class ProximityPilotState { Unknown, Unplugged, Plugged };

// Read once per 200 ms task. A missing CAN report is unknown, never unplugged.
class CanProximityPilot {
public:
  void Update(bool plugged) {
    // Publish the state and receive counter in one atomic word, since CAN can
    // interrupt the task consuming it. Bit zero is the physical plug state.
    sample = ((sample + 2u) & ~1u) | (plugged ? 1u : 0u);
  }

  ProximityPilotState Read() {
    const uint32_t current = sample;
    if (current == lastSample)
      return ProximityPilotState::Unknown;
    lastSample = current;
    return (current & 1u) ? ProximityPilotState::Plugged
                          : ProximityPilotState::Unplugged;
  }

  void Reset() { lastSample = sample; }

private:
  volatile uint32_t sample = 0;
  uint32_t lastSample = 0;
};

class ProximityPilotRearm {
public:
  // Returns true only on a new plug-in following five confirmed unplugged
  // samples (5 x 200 ms). Unknown data interrupts an incomplete confirmation.
  bool Update(ProximityPilotState state, bool locked) {
    if (state == ProximityPilotState::Plugged) {
      const bool rearm = locked && unplugConfirmed;
      Restore(false);
      return rearm;
    }

    if (!locked) {
      Restore(false);
    } else if (state == ProximityPilotState::Unplugged) {
      if (unplugTicks < 5)
        ++unplugTicks;
      if (unplugTicks >= 5)
        unplugConfirmed = true;
    } else {
      unplugTicks = 0;
    }
    return false;
  }

  bool UnplugConfirmed() const { return unplugConfirmed; }

  void Restore(bool confirmed) {
    unplugConfirmed = confirmed;
    unplugTicks = 0;
  }

private:
  bool unplugConfirmed = false;
  uint8_t unplugTicks = 0;
};

#endif // PROXIMITYPILOT_H_INCLUDED
