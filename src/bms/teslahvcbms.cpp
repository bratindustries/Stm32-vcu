#include "bms/teslahvcbms.h"

#if defined(__arm__) || defined(__thumb__)
#include <libopencm3/cm3/cortex.h>
#else
#define CM_ATOMIC_CONTEXT() ((void)0)
#endif

// Signal definitions: https://github.com/joshwardell/model3dbc
// Cross-checked against Battery-Emulator's TeslaBattery decoder:
// https://github.com/dalathegreat/Battery-Emulator/blob/main/Software/src/battery/TESLA-BATTERY.cpp
// 0x332 is multiplexed: page 0 temperatures, page 1 brick voltages.
static uint16_t ReadLe16(const uint8_t *data) {
  return data[0] | (uint16_t(data[1]) << 8);
}

void TeslaHvcBMS::SetCanInterface(CanHardware *c) {
  can = c;
  can->RegisterUserMessage(0x332);
  can->RegisterUserMessage(0x132);
  can->RegisterUserMessage(0x2D2);
}

void TeslaHvcBMS::DeInit() {
  CM_ATOMIC_CONTEXT();
  state = {};
  Param::SetFloat(Param::BMS_DischargeLim, 0);
}

void TeslaHvcBMS::Receive(uint32_t id, const uint8_t *data, uint8_t length) {
  if (!data)
    return;
  CM_ATOMIC_CONTEXT();
  const uint16_t timeout = Param::GetInt(Param::BMS_Timeout) * 10;
  if (id == 0x332 && (length == 6 || length == 8)) {
    switch (data[0] & 3) {
    case 0:
      state.temperatureTicks = 0;
      if (data[2] != 0xFF && data[3] != 0xFF && data[3] <= data[2]) {
        state.maxTempC = data[2] * 0.5f - 40;
        state.minTempC = data[3] * 0.5f - 40;
        state.temperatureTicks = timeout;
      }
      break;
    case 1: {
      const uint16_t maxRaw = (ReadLe16(data) >> 2) & 0xFFF;
      const uint16_t minRaw = ReadLe16(data + 2) & 0xFFF;
      state.voltageTicks = 0;
      if (minRaw > 0 && minRaw <= maxRaw && maxRaw < 0xFFF) {
        state.maxCellV = maxRaw * 0.002f;
        state.minCellV = minRaw * 0.002f;
        state.voltageTicks = timeout;
      }
      break;
    }
    default:
      break;
    }
  } else if (id == 0x132 && (length == 6 || length == 8)) {
    const uint16_t voltage = ReadLe16(data);
    const uint16_t current = ReadLe16(data + 2);
    state.packTicks = voltage != 0xFFFF ? 5 : 0;
    state.currentTicks = current != 0x8000 ? 5 : 0;
    if (state.packTicks)
      state.packVoltage = voltage * 0.01f;
    // Match the existing HVC shunt: positive discharge, negative charge.
    if (state.currentTicks)
      state.current = static_cast<int16_t>(current) * 0.1f;
  } else if (id == 0x2D2 && length == 8) {
    const uint16_t limit = ReadLe16(data + 4) & 0x3FFF;
    state.limitsTicks = limit != 0x3FFF ? timeout : 0;
    state.chargeLimit = limit * 0.1f;
    const uint16_t discharge = ReadLe16(data + 6) & 0x3FFF;
    state.dischargeTicks = discharge != 0x3FFF ? timeout : 0;
    state.dischargeLimit = discharge * 0.128f;
  }
}

float TeslaHvcBMS::MaxDischargeCurrent() {
  CM_ATOMIC_CONTEXT();
  return state.dischargeTicks ? state.dischargeLimit : 0;
}

float TeslaHvcBMS::LimitDischargeTorque(float requested, float current,
                                       bool currentFresh) {
  // Torque here is before direction is applied: positive means drive.
  if (requested <= 0)
    return requested;
  CM_ATOMIC_CONTEXT();
  if (Param::GetInt(Param::ShuntType) == 0) {
    current = state.current;
    currentFresh = state.currentTicks != 0;
  }
  const float limit = MaxDischargeCurrent();
  if (!currentFresh || limit <= 0)
    return 0;
  // Match the existing DC-current limiter's gain of 1 percent torque/A.
  // Charging current must not increase the available discharge headroom.
  const float headroom = limit - (current > 0 ? current : 0);
  if (headroom <= 0)
    return 0;
  return requested < headroom ? requested : headroom;
}

float TeslaHvcBMS::MaxChargeCurrent() {
  CM_ATOMIC_CONTEXT();
  if (!state.voltageTicks || !state.temperatureTicks || !state.limitsTicks ||
      state.minCellV < Param::GetFloat(Param::BMS_VminLimit) ||
      state.maxCellV > Param::GetFloat(Param::BMS_VmaxLimit) ||
      state.minTempC < Param::GetFloat(Param::BMS_TminLimit) ||
      state.maxTempC > Param::GetFloat(Param::BMS_TmaxLimit))
    return 0;
  return state.chargeLimit;
}

void TeslaHvcBMS::Task100Ms() {
  CM_ATOMIC_CONTEXT();
  uint16_t *timers[] = {&state.voltageTicks, &state.temperatureTicks,
                        &state.limitsTicks, &state.packTicks,
                        &state.currentTicks, &state.dischargeTicks};
  for (uint16_t *ticks : timers) {
    if (*ticks)
      --*ticks;
  }
  Param::SetFloat(Param::BMS_Vmin, state.minCellV);
  Param::SetFloat(Param::BMS_Vmax, state.maxCellV);
  Param::SetFloat(Param::BMS_Tmin, state.minTempC);
  Param::SetFloat(Param::BMS_Tmax, state.maxTempC);
  Param::SetFloat(Param::BMS_ChargeLim, MaxChargeCurrent());
  Param::SetFloat(Param::BMS_DischargeLim, MaxDischargeCurrent());
  if (Param::GetInt(Param::ShuntType) == 0) {
    if (state.packTicks) {
      Param::SetFloat(Param::udc2, state.packVoltage);
      if (state.packVoltage > 20)
        Param::SetFloat(Param::udcsw, state.packVoltage - 20);
    }
    if (state.currentTicks)
      Param::SetFloat(Param::idc, state.current);
    if (state.packTicks && state.currentTicks)
      Param::SetFloat(Param::power, state.packVoltage * state.current / 1000);
  }
}
