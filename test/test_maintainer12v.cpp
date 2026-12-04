#include "dcdc/Maintainer12V.h"
#include "errormessage.h"
#include "test_list.h"

using namespace std;

// Maintenance mode clears posted errors; no hardware error service is needed.
void ErrorMessage::UnpostAll() {}

static void Tick(Maintainer12V &maintainer, int mode, int count) {
  for (int i = 0; i < count; ++i)
    maintainer.Task200Ms(mode);
}

void Maintainer12VTest::RunTest() {
  Param::SetInt(Param::wakeupDelay, 90);
  Param::SetInt(Param::allowWakeup, 1);
  Param::SetInt(Param::wakeupMin, 2);
  Param::SetFloat(Param::minVolts, 12);
  Param::SetFloat(Param::uaux, 11.5);
  Maintainer12V maintainer;

  // Ninety minutes of OFF time are required before the first wakeup.
  Tick(maintainer, MOD_RUN, 300);
  Tick(maintainer, MOD_OFF, 90 * 300 - 1);
  ASSERT(!maintainer.GetRunMaintainer());
  Tick(maintainer, MOD_OFF, 1);
  ASSERT(maintainer.GetRunMaintainer());
  Tick(maintainer, MOD_MAINTAIN, 599);
  ASSERT(maintainer.GetRunMaintainer());
  Tick(maintainer, MOD_MAINTAIN, 1);
  maintainer.Ms10Task();
  ASSERT(!maintainer.GetRunMaintainer() &&
         Param::GetInt(Param::opmode) == MOD_OFF);

  // Repeated wakeups honor cooldown, enable, duration, and voltage threshold.
  Param::SetInt(Param::allowWakeup, 0);
  Tick(maintainer, MOD_OFF, 90 * 300);
  ASSERT(!maintainer.GetRunMaintainer());
  Param::SetInt(Param::allowWakeup, 1);
  Param::SetInt(Param::wakeupMin, 0);
  Tick(maintainer, MOD_OFF, 1);
  ASSERT(!maintainer.GetRunMaintainer());
  Param::SetInt(Param::wakeupMin, 1);
  Param::SetFloat(Param::uaux, 12);
  Tick(maintainer, MOD_OFF, 1);
  ASSERT(!maintainer.GetRunMaintainer());
  Param::SetFloat(Param::uaux, 11.5);
  Tick(maintainer, MOD_OFF, 1);
  maintainer.Ms10Task();
  ASSERT(maintainer.GetRunMaintainer() &&
         Param::GetInt(Param::opmode) == MOD_MAINTAIN);

  // Cancellation must stop in the same 10 ms cycle and start a new cooldown.
  maintainer.CancelMaintainer();
  maintainer.Ms10Task();
  ASSERT(!maintainer.GetRunMaintainer() &&
         Param::GetInt(Param::opmode) == MOD_OFF);
  Tick(maintainer, MOD_OFF, 90 * 300 - 1);
  ASSERT(!maintainer.GetRunMaintainer());
  Tick(maintainer, MOD_OFF, 1);
  ASSERT(maintainer.GetRunMaintainer());

  // A new instance uses the saved delay loaded after construction.
  Maintainer12V configurable;
  Param::SetInt(Param::wakeupDelay, 2);
  configurable.ParamsChange();
  ASSERT(Param::GetInt(Param::minsUntilAllowedAgain) == 2);
  Tick(configurable, MOD_OFF, 300);
  ASSERT(!configurable.GetRunMaintainer() &&
         Param::GetInt(Param::minsUntilAllowedAgain) == 1);
  configurable.ParamsChange(); // Unrelated parameter changes preserve cooldown.
  Tick(configurable, MOD_OFF, 299);
  ASSERT(!configurable.GetRunMaintainer());
  Tick(configurable, MOD_OFF, 1);
  ASSERT(configurable.GetRunMaintainer() &&
         Param::GetInt(Param::minsUntilAllowedAgain) == 2);
  configurable.CancelMaintainer();
  Tick(configurable, MOD_OFF, 299);
  configurable.CancelMaintainer(); // Cancellation resets fractional minutes.
  Tick(configurable, MOD_OFF, 1);
  ASSERT(Param::GetInt(Param::minsUntilAllowedAgain) == 2);

  // Changing the delay restarts the countdown, including values above 255.
  Param::SetInt(Param::wakeupDelay, 1440);
  configurable.ParamsChange();
  ASSERT(Param::GetInt(Param::minsUntilAllowedAgain) == 1440);
  Tick(configurable, MOD_OFF, 300);
  ASSERT(Param::GetInt(Param::minsUntilAllowedAgain) == 1439);
  Param::SetInt(Param::wakeupDelay, 1);
  configurable.ParamsChange();
  Tick(configurable, MOD_OFF, 299);
  ASSERT(!configurable.GetRunMaintainer());
  Tick(configurable, MOD_OFF, 1);
  ASSERT(configurable.GetRunMaintainer());
}
