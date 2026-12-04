#ifndef ACCHARGECONTROL_H_INCLUDED
#define ACCHARGECONTROL_H_INCLUDED

#include "chargers/ProximityPilot.h"

class AcChargeSession {
public:
  // Keep the existing backup-register signatures. 0xAC01 was the old active
  // session marker; an interrupted active session is no longer a lock.
  enum State : uint16_t {
    Idle = 0xAC00,
    LockedPlugged = 0xAC02,
    LockedUnplugged = 0xAC03
  };

  bool IsLocked() const { return state != Idle; }
  State GetState() const { return state; }

  bool Permit(bool enabled, float bmsCurrentLimit) const {
    return enabled && !IsLocked() && bmsCurrentLimit > 0;
  }

  void ObserveRequest(bool requested) {
    if (requested && !IsLocked())
      active = true;
    // Loss of CP, BMS permission or a charge request pauses this session.
  }

  void Complete() {
    if (!IsLocked()) {
      state = LockedPlugged;
      rearm.Restore(false);
    }
    active = false;
  }

  void UpdatePilot(ProximityPilotState pilot) {
    if (active && pilot == ProximityPilotState::Unplugged)
      Complete();

    if (rearm.Update(pilot, IsLocked())) {
      state = Idle;
      active = false;
    } else if (IsLocked() && rearm.UnplugConfirmed()) {
      state = LockedUnplugged;
      active = false;
    }
  }

  void Restore(uint16_t saved, bool pilotConfigured) {
    state =
        pilotConfigured && (saved == LockedPlugged || saved == LockedUnplugged)
            ? static_cast<State>(saved)
            : Idle;
    active = false;
    rearm.Restore(state == LockedUnplugged);
  }

private:
  State state = Idle;
  bool active = false;
  ProximityPilotRearm rearm;
};

class AcChargeTimer {
public:
  void Configure(bool enabled, unsigned hour, unsigned minute,
                 unsigned durationMinutes) {
    if (enabled == timerEnabled && hour == startHour && minute == startMinute &&
        durationMinutes == duration)
      return;
    timerEnabled = enabled;
    startHour = hour;
    startMinute = minute;
    duration = durationMinutes;
    remainingTicks = duration * 300u;
    active = false;
    startSeen = false;
  }

  bool Request(unsigned day, unsigned hour, unsigned minute) {
    const uint32_t slot = day * 1440u + hour * 60u + minute;
    if (timerEnabled && hour == startHour && minute == startMinute &&
        (!startSeen || slot != lastStart)) {
      lastStart = slot;
      startSeen = true;
      if (!active && duration != 0) {
        remainingTicks = duration * 300u;
        active = true;
      }
    }
    return timerEnabled && active;
  }

  void Task200Ms(bool chargingAvailable) {
    if (active && chargingAvailable && remainingTicks != 0)
      --remainingTicks;
    if (remainingTicks == 0)
      active = false;
  }

  void Cancel() {
    active = false;
    remainingTicks = 0;
  }

  bool Active() const { return active; }
  unsigned MinutesRemaining() const { return (remainingTicks + 299u) / 300u; }

private:
  bool timerEnabled = false;
  bool active = false;
  bool startSeen = false;
  unsigned startHour = 0;
  unsigned startMinute = 0;
  unsigned duration = 0;
  uint32_t remainingTicks = 0;
  uint32_t lastStart = 0;
};

#endif // ACCHARGECONTROL_H_INCLUDED
