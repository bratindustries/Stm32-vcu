#pragma once
#include <stdint.h>

class CanHardware;

namespace M3HvcShunt {
void RegisterCanMessages(CanHardware *can);
constexpr unsigned VoltageId = 0x7AA;
constexpr unsigned CurrentId = 0x132;
constexpr unsigned SocId = 0x292;
void Receive(unsigned id, const uint8_t *data, uint8_t length);
void Reset();
void ResetVoltage();
bool CurrentFresh();
void Tick100Ms();
bool Fresh();
float PublishMeasurements();
}
