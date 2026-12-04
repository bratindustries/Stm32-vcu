#pragma once

#include "bms/bms.h"

// Tesla Model 3/Y HVC vehicle-bus telemetry. Receive is called with the
// originating bus and DLC checked by the VCU CAN callback.
class TeslaHvcBMS : public BMS {
public:
  void SetCanInterface(CanHardware *c) override;
  void DeInit() override;
  void Receive(uint32_t id, const uint8_t *data, uint8_t length);
  float MaxChargeCurrent() override;
  float MaxDischargeCurrent();
  float LimitDischargeTorque(float requested, float current, bool currentFresh);
  void Task100Ms() override;

private:
  struct State {
    float minCellV = 0;
    float maxCellV = 0;
    float minTempC = 0;
    float maxTempC = 0;
    float packVoltage = 0;
    float current = 0;
    float chargeLimit = 0;
    float dischargeLimit = 0;
    uint16_t voltageTicks = 0;
    uint16_t temperatureTicks = 0;
    uint16_t limitsTicks = 0;
    uint16_t dischargeTicks = 0;
    uint16_t packTicks = 0;
    uint16_t currentTicks = 0;
  } state;
};
