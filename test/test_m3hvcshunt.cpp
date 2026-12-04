#include "m3hvcshunt.h"
#include "params.h"
#include "test_list.h"

#include <cmath>

using namespace std;
using namespace M3HvcShunt;

static bool Near(float actual, float expected) {
  return std::fabs(actual - expected) < 0.04f;
}

static void ReceiveVoltages(uint16_t pack, uint16_t link) {
  const uint8_t frame[8] = {1,
                            uint8_t(pack),
                            uint8_t(pack >> 8),
                            uint8_t(link),
                            uint8_t(link >> 8),
                            0,
                            0,
                            0};
  Receive(VoltageId, frame, sizeof(frame));
}

static void TestBenchFrames() {
  // Same 30 V source applied to the pack input, then the inverter input.
  const uint8_t packSense[8] = {0x01, 0x2C, 0x01, 0x03, 0x00, 0, 0, 0x32};
  const uint8_t linkSense[8] = {0x01, 0x02, 0x00, 0x2C, 0x01, 1, 0, 0x2E};
  Reset();
  Receive(VoltageId, packSense, sizeof(packSense));
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(Near(Param::GetFloat(Param::udc), 0.3f));
  ASSERT(Near(Param::GetFloat(Param::udc2), 30.0f));
  ASSERT(Near(Param::GetFloat(Param::udcsw), 10.0f));
  ASSERT(!ReadMeasurements().PrechargeReady(25, 520));
  Receive(VoltageId, linkSense, sizeof(linkSense));
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(Near(Param::GetFloat(Param::udc), 30.0f));
  ASSERT(Near(Param::GetFloat(Param::udc2), 0.2f));
  ASSERT(Near(Param::GetFloat(Param::udcsw), 10.0f));
  ASSERT(!ReadMeasurements().PrechargeReady(25, 520));
  ReceiveVoltages(300, 300);
  ASSERT(ReadMeasurements().PrechargeReady(25, 520));
}

static void TestPrechargeVoltage() {
  Reset();
  ReceiveVoltages(2, 1); // Real 12 V-only trace values are close to each other.
  ASSERT(LinkFresh() && !ReadMeasurements().PrechargeReady(330, 520));
  ASSERT(!ReadMeasurements().PrechargeReady(0.1f, 520));
  ReceiveVoltages(4000, 3800);
  PublishMeasurements(ReadMeasurements(), 330);
  ASSERT(Param::GetFloat(Param::udcsw) == 380);
  ASSERT(ReadMeasurements().PrechargeReady(330, 520));
  ASSERT(!ReadMeasurements().PrechargeReady(400, 520));
  ASSERT(!ReadMeasurements().PrechargeReady(450, 520));
  ReceiveVoltages(4000, 3799);
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(4000, 4201);
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(5200, 5100);
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(4000, 3900);
  ASSERT(ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(4100, 3900);
  PublishMeasurements(ReadMeasurements(), 330);
  ASSERT(Param::GetFloat(Param::udcsw) == 390);
  ASSERT(ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(1000,
                  3900); // A previous qualifying sample cannot carry over.
  PublishMeasurements(ReadMeasurements(), 330);
  ASSERT(Param::GetFloat(Param::udcsw) == 390);
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));

  ReceiveVoltages(4000, 0);
  ASSERT(LinkFresh() && ReadMeasurements().LinkVoltage() == 0);
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
  ReceiveVoltages(0x7FFF, 3900);
  ASSERT(LinkFresh() && !ReadMeasurements().PrechargeReady(330, 520));

  ReceiveVoltages(4000, 3900);
  ResetVoltage(); // The relay command must invalidate any earlier voltage pair.
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
  const uint8_t wrongPage[8] = {2, 0xA0, 0x0F, 0x3C, 0x0F, 0, 0, 0};
  Receive(VoltageId, wrongPage, sizeof(wrongPage));
  ASSERT(!LinkFresh());
  ReceiveVoltages(4000, 3900);
  for (int i = 0; i < 19; ++i)
    Tick100Ms();
  ASSERT(ReadMeasurements().PrechargeReady(330, 520));
  Tick100Ms();
  ASSERT(!ReadMeasurements().PrechargeReady(330, 520));
}

static void TestOtherMeasurements() {
  const uint8_t noShunt[6] = {0xE2, 0x0B, 0x00, 0x80, 0x00, 0x80};
  const uint8_t signedCurrent[6] = {0xE2, 0x0B, 0x85, 0xFF, 0, 0};
  const uint8_t soc80Percent[8] = {0, 0x80, 0x0C, 0, 0, 0, 0, 0};
  Reset();
  Param::SetFloat(Param::udcsw, 40);
  Receive(CurrentId, noShunt, sizeof(noShunt));
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(!CurrentFresh() && !LinkFresh());
  ASSERT(Near(Param::GetFloat(Param::udc2), 30.42f));
  ASSERT(Param::GetFloat(Param::udcsw) == 40);
  ASSERT(!ReadMeasurements().PrechargeReady(25, 520));

  Receive(CurrentId, signedCurrent, sizeof(signedCurrent));
  Receive(SocId, soc80Percent, sizeof(soc80Percent));
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(CurrentFresh() && Near(Param::GetFloat(Param::idc), -12.3f));
  ASSERT(Param::GetFloat(Param::SOC) == 80);

  for (int i = 0; i < 5; ++i)
    Tick100Ms();
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(!CurrentFresh() && Near(Param::GetFloat(Param::idc), -12.3f));
  for (int i = 0; i < 15; ++i)
    Tick100Ms();
  PublishMeasurements(ReadMeasurements(), 25);
  ASSERT(!ReadMeasurements().socFresh && Param::GetFloat(Param::SOC) == 80);
}

void M3HvcShuntTest::RunTest() {
  TestBenchFrames();
  TestPrechargeVoltage();
  TestOtherMeasurements();
}
