#include "bms/teslahvcbms.h"
#include "test_list.h"

#include <cmath>

using namespace std;

static const uint8_t cells[6] = {0x41, 0x1F, 0x08, 0x07, 0, 0}; // 4.0/3.6 V
static const uint8_t temperatures[6] = {0, 0, 141, 100, 0, 0}; // 30.5/10 C
static const uint8_t limits[8] = {0, 0, 0, 0, 0xFB, 0, 0, 0}; // 25.1 A
static const uint8_t pack[8] = {0x40, 0x9C, 0x85, 0xFF, 0, 0, 0, 0}; // 400 V, -12.3 A

static void Configure() {
  Param::SetInt(Param::BMS_Timeout, 1);
  Param::SetFloat(Param::BMS_VminLimit, 3.0f);
  Param::SetFloat(Param::BMS_VmaxLimit, 4.2f);
  Param::SetFloat(Param::BMS_TminLimit, 5);
  Param::SetFloat(Param::BMS_TmaxLimit, 50);
  Param::SetInt(Param::ShuntType, 0);
}

static void ReceiveCells(TeslaHvcBMS &bms) {
  bms.Receive(0x332, cells, sizeof(cells));
  bms.Receive(0x332, temperatures, sizeof(temperatures));
  bms.Receive(0x2D2, limits, sizeof(limits));
}

static bool Near(float actual, float expected) {
  // Parameter storage has 1/32-unit fixed-point precision.
  return std::fabs(actual - expected) < 0.04f;
}

static void TestMeasurementsAndLimits() {
  Configure();
  TeslaHvcBMS bms;
  ASSERT(bms.MaxChargeCurrent() == 0);
  bms.Receive(0x332, cells, sizeof(cells));
  bms.Receive(0x2D2, limits, sizeof(limits));
  ASSERT(bms.MaxChargeCurrent() == 0); // Temperature page is required.
  bms.Receive(0x332, temperatures, sizeof(temperatures));
  bms.Receive(0x132, pack, sizeof(pack));
  ASSERT(Near(bms.MaxChargeCurrent(), 25.1f));
  bms.Task100Ms();
  ASSERT(Near(Param::GetFloat(Param::BMS_Vmin), 3.6f));
  ASSERT(Near(Param::GetFloat(Param::BMS_Vmax), 4.0f));
  ASSERT(Near(Param::GetFloat(Param::BMS_Tmin), 10));
  ASSERT(Near(Param::GetFloat(Param::BMS_Tmax), 30.5f));
  ASSERT(Near(Param::GetFloat(Param::BMS_ChargeLim), 25.1f));
  ASSERT(Near(Param::GetFloat(Param::udc2), 400));
  ASSERT(Near(Param::GetFloat(Param::idc), -12.3f));
  ASSERT(Near(Param::GetFloat(Param::power), -4.92f));

  Param::SetFloat(Param::BMS_VminLimit, 3.7f);
  ASSERT(bms.MaxChargeCurrent() == 0);
  Param::SetFloat(Param::BMS_VminLimit, 3.0f);
  Param::SetFloat(Param::BMS_VmaxLimit, 3.9f);
  ASSERT(bms.MaxChargeCurrent() == 0);
  Param::SetFloat(Param::BMS_VmaxLimit, 4.2f);
  Param::SetFloat(Param::BMS_TminLimit, 11);
  ASSERT(bms.MaxChargeCurrent() == 0);
  Param::SetFloat(Param::BMS_TminLimit, 5);
  Param::SetFloat(Param::BMS_TmaxLimit, 30);
  ASSERT(bms.MaxChargeCurrent() == 0);
  Param::SetFloat(Param::BMS_TmaxLimit, 50);
  ASSERT(Near(bms.MaxChargeCurrent(), 25.1f));

  const uint8_t zeroLimit[8] = {};
  bms.Receive(0x2D2, zeroLimit, 8);
  ASSERT(bms.MaxChargeCurrent() == 0);
}

static void TestTimeoutsAndInvalidFrames() {
  Configure();
  TeslaHvcBMS bms;
  ReceiveCells(bms);
  // A voltage page cannot keep a missing temperature or limit page alive.
  for (int i = 0; i < 10; ++i) {
    bms.Receive(0x332, cells, 6);
    bms.Task100Ms();
  }
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  for (int i = 0; i < 10; ++i) {
    bms.Receive(0x332, temperatures, 6);
    bms.Receive(0x2D2, limits, 8);
    bms.Task100Ms();
  }
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  for (int i = 0; i < 10; ++i) {
    bms.Receive(0x332, cells, 6);
    bms.Receive(0x332, temperatures, 6);
    bms.Task100Ms();
  }
  ASSERT(bms.MaxChargeCurrent() == 0);

  bms.DeInit();
  bms.Receive(0x332, cells, 5);
  bms.Receive(0x332, temperatures, 5);
  bms.Receive(0x2D2, limits, 6);
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  const uint8_t invalidCells[6] = {0xFD, 0x3F, 0xFF, 0x0F, 0, 0};
  bms.Receive(0x332, invalidCells, 6);
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  const uint8_t invalidTemps[6] = {0, 0, 90, 100, 0, 0}; // min > max
  bms.Receive(0x332, invalidTemps, 6);
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  const uint8_t invalidLimit[8] = {0, 0, 0, 0, 0xFF, 0xFF, 0, 0};
  bms.Receive(0x2D2, invalidLimit, 8);
  ASSERT(bms.MaxChargeCurrent() == 0);
  ReceiveCells(bms);
  bms.DeInit();
  ASSERT(bms.MaxChargeCurrent() == 0);
}

static void TestShuntOwnershipAndStaleTelemetry() {
  Configure();
  TeslaHvcBMS bms;
  Param::SetInt(Param::ShuntType, ShuntTeslaHVC);
  Param::SetFloat(Param::udc2, 123);
  Param::SetFloat(Param::udc, 122);
  Param::SetFloat(Param::idc, 42);
  Param::SetFloat(Param::power, 5);
  Param::SetFloat(Param::udcsw, 100);
  bms.Receive(0x132, pack, 8);
  bms.Task100Ms();
  ASSERT(Param::GetFloat(Param::udc2) == 123);
  ASSERT(Param::GetFloat(Param::udc) == 122);
  ASSERT(Param::GetFloat(Param::idc) == 42);
  ASSERT(Param::GetFloat(Param::power) == 5);
  ASSERT(Param::GetFloat(Param::udcsw) == 100);
  Param::SetInt(Param::ShuntType, 0);
  for (int i = 0; i < 5; ++i)
    bms.Task100Ms();
  Param::SetFloat(Param::idc, 77);
  bms.Task100Ms();
  ASSERT(Param::GetFloat(Param::idc) == 77); // Expired data is not republished.
  bms.Receive(0x132, pack, 8);
  bms.Task100Ms();
  ASSERT(Near(Param::GetFloat(Param::idc), -12.3f));
}

static void TestDischargeLimit() {
  Configure();
  TeslaHvcBMS bms;
  ASSERT(bms.MaxDischargeCurrent() == 0);
  ASSERT(bms.LimitDischargeTorque(50, 0, true) == 0);
  // High two bits are unrelated flags, not part of the 14-bit current.
  uint8_t frame[8] = {0, 0, 0, 0, 0xFB, 0, 0xE2, 0xC4}; // 1250 * .128 = 160 A
  bms.Receive(0x2D2, frame, 7);
  ASSERT(bms.MaxDischargeCurrent() == 0);
  bms.Receive(0x2D2, frame, 8);
  ASSERT(Near(bms.MaxDischargeCurrent(), 160));
  ASSERT(bms.LimitDischargeTorque(50, 0, true) == 0); // No BMS current yet.
  bms.Receive(0x132, pack, 8);
  ASSERT(Near(bms.LimitDischargeTorque(50, 999, false), 50));
  bms.Task100Ms();
  ASSERT(Near(Param::GetFloat(Param::BMS_DischargeLim), 160));

  Param::SetInt(Param::ShuntType, ShuntTeslaHVC);
  ASSERT(Near(bms.LimitDischargeTorque(50, 150, true), 10));
  ASSERT(bms.LimitDischargeTorque(50, 160, true) == 0);
  ASSERT(bms.LimitDischargeTorque(50, 170, true) == 0);
  ASSERT(Near(bms.LimitDischargeTorque(50, -100, true), 50));
  ASSERT(bms.LimitDischargeTorque(50, 0, false) == 0);
  ASSERT(bms.LimitDischargeTorque(-25, 170, false) == -25);

  // Unavailable charge current does not invalidate discharge current.
  frame[4] = 0xFF;
  frame[5] = 0x3F;
  bms.Receive(0x2D2, frame, 8);
  ASSERT(Near(bms.MaxDischargeCurrent(), 160));
  for (int i = 0; i < 9; ++i)
    bms.Task100Ms();
  ASSERT(Near(bms.MaxDischargeCurrent(), 160));
  bms.Task100Ms();
  ASSERT(bms.MaxDischargeCurrent() == 0);
  ASSERT(Param::GetFloat(Param::BMS_DischargeLim) == 0);
  ASSERT(bms.LimitDischargeTorque(50, 0, true) == 0);

  frame[4] = 0xFB;
  frame[5] = 0;
  frame[6] = frame[7] = 0;
  ReceiveCells(bms);
  bms.Receive(0x2D2, frame, 8);
  ASSERT(bms.MaxDischargeCurrent() == 0);
  ASSERT(bms.LimitDischargeTorque(50, 0, true) == 0);
  ASSERT(Near(bms.MaxChargeCurrent(), 25.1f));
  frame[6] = frame[7] = 0xFF;
  bms.Receive(0x2D2, frame, 8);
  ASSERT(bms.MaxDischargeCurrent() == 0);
  ASSERT(Near(bms.MaxChargeCurrent(), 25.1f));
  frame[6] = 0xFE;
  bms.Receive(0x2D2, frame, 8);
  ASSERT(Near(bms.MaxDischargeCurrent(), 16382 * 0.128f));
  bms.DeInit();
  ASSERT(bms.MaxDischargeCurrent() == 0);
  Param::SetInt(Param::ShuntType, 0);
}

void TeslaHvcBmsTest::RunTest() {
  TestMeasurementsAndLimits();
  TestTimeoutsAndInvalidFrames();
  TestShuntOwnershipAndStaleTelemetry();
  TestDischargeLimit();
}
