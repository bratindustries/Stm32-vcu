#include "m3hvcshunt.h"

#include "canhardware.h"
#include "params.h"

#if defined(__arm__) || defined(__thumb__)
#include <libopencm3/cm3/cortex.h>
#else
// The host tests receive frames and advance time on a single thread.
#define CM_ATOMIC_CONTEXT() ((void)0)
#endif

namespace M3HvcShunt {
// Page 1 repeats about once per second. Times are in 100 ms ticks.
static constexpr uint8_t VoltageTimeout = 20;
static constexpr uint8_t CurrentTimeout = 5;
static constexpr uint8_t SocTimeout = 20;
static constexpr int PrechargeMarginDecivolts = 200;

struct TimedMeasurement {
  uint16_t raw;
  uint8_t ticks;

  void Receive(uint16_t value, uint8_t timeout) {
    raw = value;
    ticks = timeout;
  }

  void Tick() {
    if (ticks)
      --ticks;
  }
};

static TimedMeasurement link, pack, backupPack, current, soc;

static uint16_t ReadLe16(const uint8_t *bytes) {
  return bytes[0] | (uint16_t(bytes[1]) << 8);
}

void RegisterCanMessages(CanHardware *can) {
  can->RegisterUserMessage(VoltageId);
  can->RegisterUserMessage(CurrentId);
  can->RegisterUserMessage(SocId);
}

void Receive(uint32_t id, const uint8_t *data, uint8_t length) {
  if (id == VoltageId && length == 8 && (data[0] & 0x0F) == 1) {
    // In the brat-testing harness, bytes 1-2 sense the battery and bytes
    // 3-4 sense the inverter side of the contactor (zero-based offsets).
    const uint16_t packRaw = ReadLe16(data + 1);
    const uint16_t linkRaw = ReadLe16(data + 3);
    CM_ATOMIC_CONTEXT();
    pack.Receive(packRaw, packRaw < 0x7FFF ? VoltageTimeout : 0);
    link.Receive(linkRaw, linkRaw < 0x7FFF ? VoltageTimeout : 0);
  } else if (id == CurrentId && (length == 6 || length == 8)) {
    const uint16_t packRaw = ReadLe16(data);
    const uint16_t currentRaw = ReadLe16(data + 2);
    CM_ATOMIC_CONTEXT();
    backupPack.Receive(packRaw, packRaw != 0xFFFF ? CurrentTimeout : 0);
    current.Receive(currentRaw, currentRaw != 0x8000 ? CurrentTimeout : 0);
  } else if (id == SocId && length == 8) {
    const uint16_t socRaw = (data[1] >> 2) | ((data[2] & 0x0F) << 6);
    CM_ATOMIC_CONTEXT();
    soc.Receive(socRaw, socRaw <= 1000 ? SocTimeout : 0);
  }
}

void Reset() {
  CM_ATOMIC_CONTEXT();
  link = pack = backupPack = current = soc = {};
}

void ResetVoltage() {
  CM_ATOMIC_CONTEXT();
  link.ticks = pack.ticks = 0;
}

void Tick100Ms() {
  CM_ATOMIC_CONTEXT();
  link.Tick();
  pack.Tick();
  backupPack.Tick();
  current.Tick();
  soc.Tick();
}

bool LinkFresh() {
  CM_ATOMIC_CONTEXT();
  return link.ticks != 0;
}

bool CurrentFresh() {
  CM_ATOMIC_CONTEXT();
  return current.ticks != 0;
}

Measurements ReadMeasurements() {
  CM_ATOMIC_CONTEXT();
  return {link.raw,
          pack.raw,
          backupPack.raw,
          static_cast<int16_t>(current.raw),
          soc.raw,
          link.ticks != 0,
          pack.ticks != 0,
          backupPack.ticks != 0,
          current.ticks != 0,
          soc.ticks != 0};
}

float Measurements::LinkVoltage() const { return linkDecivolts / 10.0f; }

static bool PackAboveMinimum(const Measurements &measurements,
                             float minimumPackVoltage) {
  return measurements.packFresh &&
         measurements.packDecivolts > PrechargeMarginDecivolts &&
         measurements.packDecivolts / 10.0f > minimumPackVoltage;
}

bool Measurements::PrechargeReady(float minimumPackVoltage,
                                  float voltageLimit) const {
  // Both values must come from the same HVC voltage page. 0x132 can report
  // pack telemetry on its own, but gives no inverter-side measurement.
  const float packVoltage = packDecivolts / 10.0f;
  const int delta = int(packDecivolts) - int(linkDecivolts);
  return linkFresh && PackAboveMinimum(*this, minimumPackVoltage) &&
         LinkVoltage() < voltageLimit && packVoltage < voltageLimit &&
         delta >= -PrechargeMarginDecivolts &&
         delta <= PrechargeMarginDecivolts;
}

void PublishMeasurements(const Measurements &measurements,
                         float minimumPackVoltage) {
  // Keep the last reading in the parameter database when a signal expires.
  if (measurements.linkFresh)
    Param::SetFloat(Param::udc, measurements.LinkVoltage());
  const float currentAmps = measurements.currentDeciamps / 10.0f;
  if (measurements.currentFresh)
    Param::SetFloat(Param::idc, currentAmps);
  if (measurements.packFresh || measurements.backupPackFresh) {
    const float packVoltage = measurements.packFresh
                                  ? measurements.packDecivolts / 10.0f
                                  : measurements.backupPackCentivolts / 100.0f;
    Param::SetFloat(Param::udc2, packVoltage);
    if (measurements.currentFresh)
      Param::SetFloat(Param::power, packVoltage * currentAmps / 1000.0f);
  }
  if (PackAboveMinimum(measurements, minimumPackVoltage)) {
    // Match ISA_udcsw and publish a target 20 V below the measured pack.
    const float switchVoltage =
        (measurements.packDecivolts - PrechargeMarginDecivolts) / 10.0f;
    Param::SetFloat(Param::udcsw, switchVoltage);
  }
  if (measurements.socFresh)
    Param::SetFloat(Param::SOC, measurements.socTenths / 10.0f);
}
} // namespace M3HvcShunt
