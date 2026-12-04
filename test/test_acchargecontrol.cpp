#include "chargers/AcChargeControl.h"
#include "chargers/ElconCharger.h"
#include "chargers/OutlanderHeartBeat.h"
#include "chargers/outlanderCharger.h"
#include "test_list.h"

using namespace std;

CanHardware::CanHardware() {}
void OutlanderHeartBeat::SetCanInterface(CanHardware *) {}
void OutlanderHeartBeat::SetPullInEVSE(bool) {}

class ChargeTestCan : public CanHardware {
public:
  void SetBaudrate(baudrates) override {}
  void Send(uint32_t id, uint32_t data[2], uint8_t) override {
    lastId = id;
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
    for (int i = 0; i < 8; ++i)
      lastData[i] = bytes[i];
  }
  uint32_t lastId = 0;
  uint8_t lastData[8] = {0};

private:
  void ConfigureFilters() override {}
};

static void TestInterruptedSession() {
  AcChargeSession session;
  session.UpdatePilot(ProximityPilotState::Plugged);
  session.ObserveRequest(session.Permit(true, 20));
  // An EVSE outage removes the request, but the cable remains connected.
  for (int i = 0; i < 600; ++i) {
    session.ObserveRequest(false);
    session.UpdatePilot(ProximityPilotState::Plugged);
  }
  ASSERT(!session.IsLocked());
  ASSERT(session.Permit(true, 20));
  session.ObserveRequest(true); // EVSE recovered; no PP cycle is needed.

  // BMS zero current and manual disable block charging without a latch.
  ASSERT(!session.Permit(true, 0));
  ASSERT(!session.Permit(true, -1));
  ASSERT(!session.Permit(false, 20));
  session.ObserveRequest(false);
  ASSERT(!session.IsLocked() && session.Permit(true, 20));

  // CAN silence cannot impersonate a physical removal.
  for (int i = 0; i < 100; ++i)
    session.UpdatePilot(ProximityPilotState::Unknown);
  ASSERT(!session.IsLocked());
  session.UpdatePilot(ProximityPilotState::Plugged);
  ASSERT(session.Permit(true, 20));
}

static void TestCompletionAndUnplug() {
  AcChargeSession completed;
  completed.ObserveRequest(true);
  completed.Complete();
  for (int i = 0; i < 100; ++i) {
    completed.ObserveRequest(false);
    completed.UpdatePilot(ProximityPilotState::Plugged);
    completed.ObserveRequest(true);
  }
  ASSERT(completed.IsLocked() && !completed.Permit(true, 20));

  AcChargeSession unplugged;
  unplugged.UpdatePilot(ProximityPilotState::Unplugged); // Boot without a plug.
  ASSERT(!unplugged.IsLocked());
  unplugged.UpdatePilot(ProximityPilotState::Plugged);
  unplugged.ObserveRequest(true);
  unplugged.ObserveRequest(false); // Physical unplug during an EVSE pause.
  unplugged.UpdatePilot(ProximityPilotState::Unplugged);
  ASSERT(unplugged.IsLocked() && !unplugged.Permit(true, 20));
  unplugged.UpdatePilot(ProximityPilotState::Plugged); // Short PP glitch.
  ASSERT(unplugged.IsLocked());
  for (int i = 0; i < 4; ++i)
    unplugged.UpdatePilot(ProximityPilotState::Unplugged);
  ASSERT(unplugged.GetState() == AcChargeSession::LockedPlugged);
  unplugged.UpdatePilot(ProximityPilotState::Unknown); // Break confirmation.
  unplugged.UpdatePilot(ProximityPilotState::Plugged);
  ASSERT(unplugged.IsLocked());
  for (int i = 0; i < 5; ++i)
    unplugged.UpdatePilot(ProximityPilotState::Unplugged);
  ASSERT(unplugged.GetState() == AcChargeSession::LockedUnplugged);
  unplugged.UpdatePilot(ProximityPilotState::Unknown);
  ASSERT(unplugged.IsLocked());
  unplugged.UpdatePilot(ProximityPilotState::Plugged);
  ASSERT(!unplugged.IsLocked() && unplugged.Permit(true, 20));
}

static void TestSavedSession() {
  AcChargeSession restored;
  restored.Restore(0xAC01, true); // Legacy active-session record.
  ASSERT(!restored.IsLocked());
  restored.Restore(0xffff, true);
  ASSERT(!restored.IsLocked());
  restored.Restore(AcChargeSession::LockedPlugged, true);
  restored.UpdatePilot(ProximityPilotState::Unknown);
  restored.UpdatePilot(ProximityPilotState::Plugged);
  ASSERT(restored.IsLocked() && !restored.Permit(true, 20));
  restored.Restore(AcChargeSession::LockedUnplugged, true);
  restored.UpdatePilot(ProximityPilotState::Unknown);
  ASSERT(restored.IsLocked());
  restored.UpdatePilot(ProximityPilotState::Plugged);
  ASSERT(!restored.IsLocked());
  restored.Restore(AcChargeSession::LockedPlugged, false);
  ASSERT(!restored.IsLocked()); // Legacy reset when no PP is configured.
}

static void TickTimer(AcChargeTimer &timer, bool available, unsigned ticks) {
  for (unsigned i = 0; i < ticks; ++i)
    timer.Task200Ms(available);
}

static void TestTimerRecoveryAndExpiry() {
  AcChargeTimer timer;
  timer.Configure(true, 2, 30, 2);
  ASSERT(!timer.Request(1, 2, 29));
  ASSERT(timer.Request(1, 2, 30));
  TickTimer(timer, true, 300); // One minute used.
  ASSERT(timer.MinutesRemaining() == 1);
  TickTimer(timer, false, 3000); // Ten-minute EVSE interruption.
  ASSERT(timer.MinutesRemaining() == 1 && timer.Request(1, 2, 41));
  timer.Configure(true, 2, 30, 2); // Unrelated parameter notification.
  ASSERT(timer.MinutesRemaining() == 1 && timer.Active());
  TickTimer(timer, true, 299);
  ASSERT(timer.Active() && timer.MinutesRemaining() == 1);
  TickTimer(timer, true, 1);
  ASSERT(!timer.Active() && timer.MinutesRemaining() == 0);
  ASSERT(
      !timer.Request(1, 2, 30)); // Cannot re-trigger inside the start minute.
  ASSERT(!timer.Request(1, 2, 42));
  ASSERT(timer.Request(2, 2, 30)); // Next day's scheduled session.
  ASSERT(timer.MinutesRemaining() == 2);
  timer.Cancel();
  ASSERT(!timer.Request(2, 2, 30));
  timer.Configure(false, 2, 30, 2); // Explicit disable cancels permission.
  ASSERT(!timer.Active() && !timer.Request(3, 2, 30));
  timer.Configure(true, 2, 30, 0);
  ASSERT(!timer.Request(3, 2, 30));
}

static void TestOutlanderRecovery() {
  ChargeTestCan can;
  outlanderCharger charger;
  charger.SetCanInterface(&can);
  Param::SetInt(Param::interface, ChargeInterfaces::Unused);
  Param::SetInt(Param::PlugDet, 1);
  Param::SetInt(Param::Voltspnt, 395);
  Param::SetInt(Param::udc, 350);
  Param::SetInt(Param::opmode, MOD_OFF);
  charger.ControlCharge(false, false);
  ASSERT(charger.ControlCharge(true, false)); // PP permits initial wakeup.
  Param::SetInt(Param::opmode, MOD_CHARGE);
  charger.Task100Ms();
  uint32_t data[2] = {0, 0};
  uint8_t *bytes = reinterpret_cast<uint8_t *>(data);
  bytes[3] = 50; // Valid 30 A AC pilot.
  for (int i = 0; i < 3; ++i) {
    charger.DecodeCAN(0x38A, data);
    charger.Task100Ms();
  }
  ASSERT(charger.ChargingAvailable() && can.lastData[2] > 0);

  AcChargeTimer timer;
  timer.Configure(true, 2, 30, 1);
  timer.Request(1, 2, 30);
  bytes[3] = 0; // EVSE loses power, but PP remains connected.
  for (int i = 0; i < 301; ++i) {
    charger.DecodeCAN(0x38A, data);
    charger.Task100Ms();
    timer.Task200Ms(charger.ChargingAvailable());
  }
  ASSERT(!charger.ChargingAvailable() && can.lastData[2] == 0);
  ASSERT(!charger.ControlCharge(true, false)); // Pilot timeout reached.
  ASSERT(timer.MinutesRemaining() == 1);
  Param::SetInt(Param::opmode, MOD_OFF);
  charger.Task100Ms();
  ASSERT(!charger.ControlCharge(true, false));
  charger.DecodeCAN(0x38A, data); // Zero duty cannot clear the timeout.
  ASSERT(!charger.ControlCharge(true, false));
  bytes[3] = 50;
  charger.DecodeCAN(0x38A, data);
  ASSERT(charger.ControlCharge(true, false)); // Fresh CP restores permission.
  ASSERT(Param::GetInt(Param::PlugDet) == 1);
  Param::SetInt(Param::opmode, MOD_CHARGE);
  charger.Task100Ms();
  ASSERT(!charger.ChargingAvailable()); // Fresh pilot needed after precharge.
  for (int i = 0; i < 3; ++i) {
    charger.DecodeCAN(0x38A, data);
    charger.Task100Ms();
  }
  ASSERT(can.lastData[2] > 0);
  AcChargeSession session;
  bool permit = session.Permit(true, 0); // BMS veto reaches the charger.
  ASSERT(!charger.ControlCharge(permit, permit));
  charger.Task100Ms();
  ASSERT(can.lastData[2] == 0 && !session.IsLocked());
  ASSERT(charger.ControlCharge(session.Permit(true, 10), false));
  Param::SetInt(Param::opmode, MOD_OFF);
  charger.Task100Ms();
}

static void TestElconDisable() {
  ChargeTestCan can;
  ElconCharger charger;
  charger.SetCanInterface(&can);
  Param::SetInt(Param::udc, 350);
  Param::SetInt(Param::Voltspnt, 395);
  Param::SetInt(Param::Pwrspnt, 3000);
  Param::SetInt(Param::BMS_ChargeLim, 10);
  ASSERT(charger.ControlCharge(true, true));
  charger.Task200Ms();
  ASSERT(can.lastData[4] == 0 && (can.lastData[2] || can.lastData[3]));
  ASSERT(!charger.ControlCharge(false, false));
  charger.Task200Ms();
  ASSERT(can.lastData[4] == 1 && can.lastData[2] == 0 && can.lastData[3] == 0);
}

static void TestOutlanderWakeRetry() {
  ChargeTestCan can;
  outlanderCharger charger;
  charger.SetCanInterface(&can);
  Param::SetInt(Param::interface, ChargeInterfaces::Unused);
  Param::SetInt(Param::PlugDet, 1);
  Param::SetInt(Param::opmode, MOD_OFF);
  charger.ControlCharge(false, false);
  ASSERT(charger.ControlCharge(true, false));
  Param::SetInt(Param::opmode, MOD_CHARGE);
  // OBC never reports CP, as with an EVSE that is still powered off.
  for (int i = 0; i < 302; ++i)
    charger.Task100Ms();
  ASSERT(!charger.ControlCharge(true, false));
  ASSERT(can.lastData[2] == 0);
  Param::SetInt(Param::opmode, MOD_OFF);
  for (int i = 0; i < 599; ++i)
    charger.Task100Ms();
  ASSERT(!charger.ControlCharge(true, false));
  charger.Task100Ms();
  ASSERT(charger.ControlCharge(true, false)); // One minute idle before retry.
  ASSERT(!charger.ChargingAvailable());
  Param::SetInt(Param::opmode, MOD_CHARGE);
  charger.Task100Ms();
  ASSERT(can.lastData[2] == 0); // Wakeup alone cannot request charge current.
  charger.ControlCharge(false, false); // BMS/manual stop also cancels retries.
  Param::SetInt(Param::opmode, MOD_OFF);
  charger.Task100Ms();
}

void AcChargeControlTest::RunTest() {
  TestInterruptedSession();
  TestCompletionAndUnplug();
  TestSavedSession();
  TestTimerRecoveryAndExpiry();
  TestOutlanderRecovery();
  TestElconDisable();
  TestOutlanderWakeRetry();
}
