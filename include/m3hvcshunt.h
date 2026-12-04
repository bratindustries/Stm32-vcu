#pragma once

#include <stdint.h>

class CanHardware;

namespace M3HvcShunt {
constexpr uint32_t VoltageId = 0x7AA;
constexpr uint32_t CurrentId = 0x132;
constexpr uint32_t SocId = 0x292;

struct Measurements {
  uint16_t linkDecivolts;
  uint16_t packDecivolts;
  uint16_t backupPackCentivolts;
  int16_t currentDeciamps;
  uint16_t socTenths;
  bool linkFresh;
  bool packFresh;
  bool backupPackFresh;
  bool currentFresh;
  bool socFresh;

  float LinkVoltage() const;
  bool PrechargeReady(float minimumPackVoltage, float voltageLimit) const;
};

void RegisterCanMessages(CanHardware *can);
void Receive(uint32_t id, const uint8_t *data, uint8_t length);
void Reset();
void ResetVoltage();
void Tick100Ms();
bool LinkFresh();
bool CurrentFresh();
Measurements ReadMeasurements();
void PublishMeasurements(const Measurements &measurements,
                         float minimumPackVoltage);
} // namespace M3HvcShunt
