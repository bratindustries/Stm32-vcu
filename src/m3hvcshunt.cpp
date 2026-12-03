#include "m3hvcshunt.h"
#include "params.h"
#include "canhardware.h"
#include <libopencm3/cm3/cortex.h>

namespace M3HvcShunt {
// Timeouts in 100 ms ticks.
constexpr uint8_t VoltageTimeout = 20;
constexpr uint8_t PackVoltageTimeout = 5;
constexpr uint8_t CurrentTimeout = 5;
constexpr uint8_t SocTimeout = 20;

void RegisterCanMessages(CanHardware *can) {
  can->RegisterUserMessage(VoltageId);
  can->RegisterUserMessage(CurrentId);
  can->RegisterUserMessage(SocId);
}

// Page 1 is broadcast about once per second on the bench HVC.
static volatile uint8_t hvcTicks = 0;
static uint16_t hvcLinkDecivolts, hvcPackDecivolts;

static volatile uint8_t currentTicks, packVoltageTicks, socTicks;
static int16_t currentDeciamps;
static uint16_t socTenths, packCentivolts;

void Reset() {
  CM_ATOMIC_CONTEXT();
  currentTicks = packVoltageTicks = socTicks = hvcTicks = 0;
  packCentivolts = 0;
}

bool CurrentFresh() { return currentTicks != 0; }

void ResetVoltage() {
  CM_ATOMIC_CONTEXT();
  hvcTicks = 0;
}

void Receive(unsigned id, const uint8_t *data, uint8_t length) {
  if (id == CurrentId && (length == 6 || length == 8)) {
    CM_ATOMIC_CONTEXT();
    const uint16_t raw = data[2] | (uint16_t(data[3]) << 8);
    currentDeciamps = static_cast<int16_t>(raw);
    currentTicks = raw == 0x8000 ? 0 : CurrentTimeout;
    packCentivolts = data[0] | (uint16_t(data[1]) << 8);
    packVoltageTicks = packCentivolts == 0xFFFF ? 0 : PackVoltageTimeout;
    return;
  }
  if (id == SocId && length == 8) {
    CM_ATOMIC_CONTEXT();
    socTenths = (data[1] >> 2) | ((data[2] & 0x0F) << 6);
    socTicks = socTenths <= 1000 ? SocTimeout : 0;
    return;
  }
  if (id != VoltageId || length != 8 || (data[0] & 0x0F) != 1)
    return;
  const uint16_t link = data[1] | (uint16_t(data[2]) << 8);
  const uint16_t pack = data[3] | (uint16_t(data[4]) << 8);
  CM_ATOMIC_CONTEXT();
  // Reject negative/unavailable codes and unpowered sense inputs.
  if (link >= 0x7FFF || pack == 0 || pack >= 0x7FFF) {
    hvcTicks = 0;
    return;
  }
  hvcLinkDecivolts = link;
  hvcPackDecivolts = pack;
  hvcTicks = VoltageTimeout;
}

bool Fresh() { return hvcTicks != 0; }

void Tick100Ms() {
  CM_ATOMIC_CONTEXT();
  if (hvcTicks)
    --hvcTicks;
  if (currentTicks)
    --currentTicks;
  if (packVoltageTicks)
    --packVoltageTicks;
  if (socTicks)
    --socTicks;
}

float PublishMeasurements() {
  uint16_t linkRaw, packRaw, socRaw;
  int16_t ampsRaw;
  bool validVoltage;
  {
    CM_ATOMIC_CONTEXT();
    validVoltage = hvcTicks != 0;
    linkRaw = validVoltage ? hvcLinkDecivolts : 0;
    packRaw = validVoltage ? hvcPackDecivolts :
        (packVoltageTicks ? packCentivolts / 10 : 0);
    ampsRaw = currentTicks ? currentDeciamps : 0;
    socRaw = socTicks ? socTenths : 0;
  }
  const float link = linkRaw * 0.1f;
  const float pack = packRaw * 0.1f;
  const float current = ampsRaw * 0.1f;
  Param::SetFloat(Param::udc, link);
  if (validVoltage && pack > Param::GetFloat(Param::udcmin) && pack > 20)
    Param::SetFloat(Param::udcsw, pack - 20);
  Param::SetFloat(Param::idc, current);
  Param::SetFloat(Param::SOC, socRaw * 0.1f);
  Param::SetFloat(Param::udc2, pack);
  Param::SetFloat(Param::power, pack * current / 1000.0f);
  return link;
}
}
