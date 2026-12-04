#include "chargers/CPC.h"
#include "chargers/Foccci.h"
#include "chargers/NissanPDM.h"
#include "chargers/ProximityPilot.h"
#include "inverters/i3LIM.h"
#include "test_list.h"
#include "vehicles/NissLeafMng.h"

using namespace std;

// These tests exercise reception, not CAN transmission or Leaf VCM output.
bool CanHardware::RegisterUserMessage(uint32_t, uint32_t) { return true; }
void NissLeafMng::SetCanInterface(CanHardware *) {}
void NissLeafMng::Task10Ms(int16_t) {}
void NissLeafMng::Task100Ms() {}

static void TestLocalPilot() {
  ProximityPilotRearm rearm;
  for (int i = 0; i < 4; ++i)
    rearm.Update(ProximityPilotState::Unplugged, true);
  ASSERT(!rearm.UnplugConfirmed());
  ASSERT(!rearm.Update(ProximityPilotState::Plugged, true));

  for (int i = 0; i < 5; ++i)
    rearm.Update(ProximityPilotState::Unplugged, true);
  ASSERT(rearm.UnplugConfirmed());
  ASSERT(rearm.Update(ProximityPilotState::Plugged, true));
  ASSERT(!rearm.Update(ProximityPilotState::Plugged, true));

  // Unplug time before a session locks must not qualify a later reset.
  for (int i = 0; i < 10; ++i)
    rearm.Update(ProximityPilotState::Unplugged, false);
  ASSERT(!rearm.Update(ProximityPilotState::Plugged, true));
}

static void TestRestart() {
  ProximityPilotRearm rearm;
  rearm.Restore(false); // Active/locked while plugged at the time of reset.
  for (int i = 0; i < 10; ++i)
    rearm.Update(ProximityPilotState::Unknown, true);
  ASSERT(!rearm.Update(ProximityPilotState::Plugged, true));

  rearm.Restore(true); // Physical unplug was confirmed before reset.
  ASSERT(!rearm.Update(ProximityPilotState::Unknown, true));
  ASSERT(rearm.UnplugConfirmed());
  ASSERT(rearm.Update(ProximityPilotState::Plugged, true));
}

template <class Device>
static void TestCanPilot(int id, int plugByte, uint8_t pluggedValue) {
  Device device;
  CanProximityPilot &pilot = device.GetProximityPilot();
  ProximityPilotRearm rearm;
  uint32_t data[2] = {0, 0};
  uint8_t *bytes = reinterpret_cast<uint8_t *>(data);

  // Default PlugDet=0 and unrelated CAN frames cannot count as unplugged.
  Param::SetInt(Param::PlugDet, 0);
  for (int i = 0; i < 10; ++i) {
    device.DecodeCAN(0x123, data);
    rearm.Update(pilot.Read(), true);
  }
  ASSERT(!rearm.UnplugConfirmed());

  bytes[plugByte] = pluggedValue;
  device.DecodeCAN(id, data);
  ASSERT(pilot.Read() == ProximityPilotState::Plugged);
  ASSERT(pilot.Read() == ProximityPilotState::Unknown);

  // One unplug report followed by silence must never qualify a full unplug.
  bytes[plugByte] = 0;
  device.DecodeCAN(id, data);
  rearm.Update(pilot.Read(), true);
  for (int i = 0; i < 10; ++i)
    rearm.Update(pilot.Read(), true);
  ASSERT(!rearm.UnplugConfirmed());
  bytes[plugByte] = pluggedValue;
  device.DecodeCAN(id, data);
  ASSERT(!rearm.Update(pilot.Read(), true));

  // A lost report restarts an incomplete unplug confirmation.
  bytes[plugByte] = 0;
  for (int i = 0; i < 4; ++i) {
    device.DecodeCAN(id, data);
    rearm.Update(pilot.Read(), true);
  }
  rearm.Update(pilot.Read(), true);
  device.DecodeCAN(id, data);
  rearm.Update(pilot.Read(), true);
  ASSERT(!rearm.UnplugConfirmed());
  bytes[plugByte] = pluggedValue;
  device.DecodeCAN(id, data);
  ASSERT(!rearm.Update(pilot.Read(), true));

  bytes[plugByte] = 0;
  for (int i = 0; i < 5; ++i) {
    device.DecodeCAN(id, data);
    rearm.Update(pilot.Read(), true);
  }
  ASSERT(rearm.UnplugConfirmed());
  ASSERT(!rearm.Update(pilot.Read(), true)); // Silence is not a new plug-in.
  bytes[plugByte] = pluggedValue;
  device.DecodeCAN(id, data);
  ASSERT(rearm.Update(pilot.Read(), true));
  ASSERT(!rearm.UnplugConfirmed());

  // A filter/bus reconfiguration discards the old received sample.
  device.DecodeCAN(id, data);
  pilot.Reset();
  ASSERT(pilot.Read() == ProximityPilotState::Unknown);
}

static void TestIndependentSources() {
  NissanPDM leaf;
  i3LIMClass lim;
  uint32_t leafData[2] = {0, 0};
  reinterpret_cast<uint8_t *>(leafData)[5] = 0x08;
  leaf.DecodeCAN(0x390, leafData);
  uint32_t limData[2] = {0, 0};
  lim.DecodeCAN(0x3B4, limData);
  ASSERT(Param::GetInt(Param::PlugDet) == 0);
  ASSERT(leaf.GetProximityPilot().Read() == ProximityPilotState::Plugged);
  ASSERT(lim.GetProximityPilot().Read() == ProximityPilotState::Unplugged);

  reinterpret_cast<uint8_t *>(leafData)[5] = 0x04; // Leaf 16 A plug encoding.
  leaf.DecodeCAN(0x390, leafData);
  ASSERT(leaf.GetProximityPilot().Read() == ProximityPilotState::Plugged);
}

template <class Device> static void TestPortStandby() {
  Device device;
  uint32_t data[2] = {0, 0};
  uint8_t *bytes = reinterpret_cast<uint8_t *>(data);
  bytes[3] = 3; // Ready to charge.
  bytes[4] = 2; // Physical plug present.
  device.DecodeCAN(0x357, data);
  ASSERT(device.GetProximityPilot().Read() == ProximityPilotState::Plugged);
  bytes[3] = 0; // Charging stopped, cable still present.
  device.DecodeCAN(0x357, data);
  ASSERT(device.GetProximityPilot().Read() == ProximityPilotState::Plugged);
  bytes[4] = 3; // Plug error must not be interpreted as an unplug.
  device.DecodeCAN(0x357, data);
  ASSERT(device.GetProximityPilot().Read() == ProximityPilotState::Plugged);
}

static void TestLeafPowerAvailability() {
  NissanPDM leaf;
  uint32_t data[2] = {0, 0};
  uint8_t *bytes = reinterpret_cast<uint8_t *>(data);
  bytes[3] = 0x08; // OBC reports 110 V AC.
  bytes[5] = 0x08; // Plug remains present throughout the interruption.
  bytes[6] = 20;   // Nonzero available power.
  leaf.DecodeCAN(0x390, data);
  ASSERT(leaf.ChargingAvailable());
  bytes[3] = 0;
  leaf.DecodeCAN(0x390, data);
  ASSERT(!leaf.ChargingAvailable());
  bytes[3] = 0x10; // OBC reports 230 V AC after power returns.
  leaf.DecodeCAN(0x390, data);
  ASSERT(leaf.ChargingAvailable());
  bytes[6] = 0;
  leaf.DecodeCAN(0x390, data);
  ASSERT(!leaf.ChargingAvailable());
}

void ProximityPilotTest::RunTest() {
  TestLocalPilot();
  TestRestart();
  TestCanPilot<NissanPDM>(0x390, 5, 0x08);
  TestCanPilot<i3LIMClass>(0x3B4, 2, 0x01);
  TestCanPilot<CPCClass>(0x357, 4, 0x02);
  TestCanPilot<FoccciClass>(0x357, 4, 0x02);
  TestIndependentSources();
  TestPortStandby<CPCClass>();
  TestPortStandby<FoccciClass>();
  TestLeafPowerAvailability();
}
