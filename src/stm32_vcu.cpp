/*
 * This file is part of the ZombieVerter project.
 *
 * Copyright (C) 2024 Tom de Bree <tom@voltinflux.com>
 * Copyright (C) 2010 Johannes Huebner <contact@johanneshuebner.com>
 * Copyright (C) 2010 Edward Cheeseman <cheesemanedward@gmail.com>
 * Copyright (C) 2009 Uwe Hermann <uwe@hermann-uwe.de>
 * Copyright (C) 2019-2022 Damien Maguire <info@evbmw.com>
 * Changes by Angus Johnson 2026 <info@bratindustries.net>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "vehicles/BMW_E31.h"
#include "vehicles/BMW_E39.h"
#include "vehicles/BMW_E65.h"
#include "CANSPI.h"
#include "chargers/CPC.h"
#include "Can_OBD2.h"
#include "inverters/Can_OI.h"
#include "vehicles/Can_VAG.h"
#include "shifters/E65_Lever.h"
#include "chargers/ElconCharger.h"
#include "dcdc/ElconDCDC.h"
#include "dcdc/Maintainer12V.h"
#include "shifters/F30_Lever.h"
#include "chargers/Foccci.h"
#include "inverters/GS450H.h"
#include "shifters/JLR_G1.h"
#include "shifters/JLR_G2.h"
#include "HVAC/MGCoolantHeater.h"
#include "chargers/NissanPDM.h"
#include "chargers/AcChargeControl.h"
#include "chargers/ProximityPilot.h"
#include "NoInverter.h"
#include "NoVehicle.h"
#include "HVAC/OutlanderCanHeater.h"
#include "chargers/OutlanderHeartBeat.h"
#include "dcdc/TeslaDCDC.h"
#include "HVAC/VWAirHeater.h"
#include "HVAC/VWCoolantHeater.h"
#include "vehicles/V_Classic.h"
#include "chargers/amperacharger.h"
#include "HVAC/amperaheater.h"
#include "anain.h"
#include "bms/bms.h"
#include "bmw_sbox.h"
#include "canmap.h"
#include "cansdo.h"
#include "chargers/chademo.h"
#include "chargers/chargerhw.h"
#include "chargers/chargerint.h"
#include "bms/daisychainbms.h"
#include "dcdc/dcdc.h"
#include "digio.h"
#include "digipot.h"
#include "errormessage.h"
#include "chargers/extCharger.h"
#include "HVAC/heater.h"
#include "hwdefs.h"
#include "hwinit.h"
#include "inverters/i3LIM.h"
#include "inverters/inverter.h"
#include "iomatrix.h"
#include "isa_shunt.h"
#include "m3hvcshunt.h"
#include "bms/kangoobms.h"
#include "bms/leafbms.h"
#include "inverters/leafinv.h"
#include "linbus.h"
#include "my_math.h"
#include "noHeater.h"
#include "no_Lever.h"
#include "nocharger.h"
#include "notused.h"
#include "chargers/outlanderCharger.h"
#include "inverters/outlanderinverter.h"
#include "param_save.h"
#include "params.h"
#include "HVAC/preheater.h"
#include "printf.h"
#include "inverters/rearoutlanderinverter.h"
#include "sdocommands.h"
#include "shifters/shifter.h"
#include "bms/simpbms.h"
#include "bms/teslahvcbms.h"
#include "stm32_can.h"
#include "stm32scheduler.h"
#include "vehicles/subaruvehicle.h"
#include "temp_meas.h"
#include "terminal.h"
#include "terminalcommands.h"
#include "chargers/teslaCharger.h"
#include "throttle.h"
#include "utils.h"
#include "vag_sbox.h"
#include "vehicles/vehicle.h"
#include <libopencm3/stm32/can.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/stm32/f1/bkp.h>
#include <libopencm3/stm32/iwdg.h>
#include <libopencm3/stm32/rtc.h>
#include <libopencm3/stm32/spi.h>
#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/usart.h>
#include <stdint.h>

#define PRECHARGE_TIMEOUT 5 // 5s

// Stored in the STM32 backup domain so an AC completion lock survives a CPU
// reset or short 12V brownout. Each value includes a signature so unrelated or
// uninitialised backup-register contents are rejected.
using PersistentAcSessionState = AcChargeSession::State;

#define PRINT_JSON 0

extern "C" void __cxa_pure_virtual() {
  while (1)
    ;
}

static Stm32Scheduler *scheduler;
static bool chargeMode = false;
static bool chargeModeDC = false;
static AcChargeSession ChgLck;
static AcChargeTimer acChargeTimer;
static PersistentAcSessionState persistentAcSessionState = AcChargeSession::Idle;
static CanHardware *canInterface[3];
// Reset at most once per charge-mode session.
static uint16_t isaSocQualifyTicks = 0;
static bool isaSocResetIssued = false;
static CanMap *canMap;
static CanSdo *canSdo;
static ChargeModes targetCharger;
static ChargeInterfaces targetChgint;
static uint8_t ChgSet; // Temp variable storing Param::Chgctrl. 0=enable,
                       // 1=disable, 2=timer.
static bool RunACChg = false;
static bool RunDCChg = true; // DC charging is controlled by its interface,
                             // not by Chgctrl.
static bool StartSig = false;
static bool ACrequest = false;
static bool initbyStart = false;
static bool initbyCharge = false;
static bool OutlanderCAN = false;
static bool ExtHVreq = false;
static bool CheckHVIL = 0;
static bool HVILok = 0;

static volatile unsigned days = 0, hours = 0, minutes = 0, seconds = 0,
                         alarm = 0; // != 0 when alarm is pending

static uint16_t rlyDly = 25;
static uint16_t prechargeMinTime = 100;
static const uint16_t DCSW_DELAY = 25; // 250 ms in the 10 ms task
static uint16_t dcswDelay = DCSW_DELAY;
static bool dcswCommanded = false;
static const uint16_t HVACTIVE_DELAY = 1; // 10 ms after DCSW is set
static uint16_t hvactiveDelay = HVACTIVE_DELAY;
static bool hvactiveCommanded = false;
static const uint16_t COOLANT_PUMP_DELAY = 25; // 250 ms after HVACTIVE is set
static uint16_t coolantPumpDelay = COOLANT_PUMP_DELAY;
static const uint16_t PRECHARGE_FAIL_NEG_DELAY = 5; // 50 ms in the 10 ms task
static uint16_t prechargeFailNegDelay = PRECHARGE_FAIL_NEG_DELAY;

// Instantiate Classes
static BMW_E31 e31Vehicle;
static BMW_E65 e65Vehicle;
static BMW_E39 e39Vehicle;
static Can_VAG vagVehicle;
static SubaruVehicle subaruVehicle;
static GS450HClass gs450Inverter;
static LeafINV leafInv;
static NissanPDM chargerPDM;
static teslaCharger ChargerTesla;
static ElconCharger ChargerElcon;
static notused UnUsed;
static noCharger nochg;
static extCharger chgdigi;
static amperaCharger ampChg;
static outlanderCharger outChg;
static FCChademo chademoFC;
static i3LIMClass LIMFC;
static CPCClass CPCcan;
static FoccciClass Focccican;
static Can_OI openInv;
static NoInverterClass NoInverter;
static OutlanderInverter outlanderInv;
static noHeater Heaternone;
static AmperaHeater amperaHeater;
static OutlanderCanHeater outlanderCanHeater;
static no_Lever NoGearLever;
static F30_Lever F30GearLever;
static E65_Lever E65GearLever;
static JLR_G1 JLRG1shift;
static JLR_G2 JLRG2shift;
static vwCoolantHeater heaterCoolantVW;
static mgCoolantHeater heaterCoolantMG;
static vwAirHeater heaterAirVW;
static NoVehicle VehicleNone;
static V_Classic classVehicle;
static Inverter *selectedInverter = &openInv;
static Vehicle *selectedVehicle = &VehicleNone;
static Heater *selectedHeater = &Heaternone;
static Chargerhw *selectedCharger = &chargerPDM;
static Chargerint *selectedChargeInt = &UnUsed;
static Shifter *selectedShifter = &NoGearLever;
static BMS BMSnone;
static SimpBMS BMSsimp;
static LeafBMS BMSleaf;
static DaisychainBMS BMSdaisychain;
static KangooBMS BMSRenaultKangoo33;
static TeslaHvcBMS BMSTeslaHVC;
static DCDC DCDCnone;
static TeslaDCDC DCDCTesla;
static ElconDCDC ElconDC;
static BMS *selectedBMS = &BMSnone;
static DCDC *selectedDCDC = &DCDCnone;
static Can_OBD2 canOBD2;
static Shifter shifterNone;
static RearOutlanderInverter rearoutlanderInv;
static LinBus *lin;
static Preheater preheater;
static Maintainer12V maintainer12V;

static bool LocalProximityPilotConfigured() {
  return Param::GetInt(Param::GPA1Func) == IOMatrix::PILOT_PROX ||
         Param::GetInt(Param::GPA2Func) == IOMatrix::PILOT_PROX;
}

static CanProximityPilot *GetCanProximityPilot() {
  // The charge-port interface owns plug detection when both it and a Leaf
  // charger are selected. Never fall back to another device on missing data.
  switch (Param::GetInt(Param::interface)) {
  case ChargeInterfaces::i3LIM:
    return &LIMFC.GetProximityPilot();
  case ChargeInterfaces::CPC:
    return &CPCcan.GetProximityPilot();
  case ChargeInterfaces::Foccci:
    return &Focccican.GetProximityPilot();
  default:
    if (Param::GetInt(Param::chargemodes) == ChargeModes::Leaf_PDM)
      return &chargerPDM.GetProximityPilot();
    return nullptr;
  }
}

static void SetPersistentAcSessionState(PersistentAcSessionState state) {
  if (persistentAcSessionState == state)
    return;

  // rtc_setup() enables write access to the backup domain. A single register
  // write is used so a brownout cannot leave a multi-register record halfway
  // updated.
  BKP_DR1 = state;
  persistentAcSessionState = state;
}

static void RestorePersistentAcSessionState() {
  const bool proxPilotConfigured =
      LocalProximityPilotConfigured() || GetCanProximityPilot() != nullptr;

  persistentAcSessionState = static_cast<PersistentAcSessionState>(BKP_DR1);
  ChgLck.Restore(persistentAcSessionState, proxPilotConfigured);
  // Clear legacy active-session markers and invalid backup contents. Only
  // actual completion/unplug locks survive a restart.
  SetPersistentAcSessionState(ChgLck.GetState());
  if (ChgLck.IsLocked())
    RunACChg = false;
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
static void Ms200Task(void) {
  int opmode = Param::GetInt(Param::opmode);
  const bool localProxPilotConfigured = LocalProximityPilotConfigured();
  CanProximityPilot *canProximityPilot = GetCanProximityPilot();
  const bool proxPilotConfigured =
      localProxPilotConfigured || canProximityPilot != nullptr;

  selectedVehicle->Task200Ms();
  if (opmode == MOD_CHARGE)
    selectedCharger->Task200Ms();

  // in chademo , we do not want to run the 200ms task unless in dc charge mode
  if (targetChgint == ChargeInterfaces::Chademo && chargeModeDC)
    selectedChargeInt->Task200Ms();
  // In case of the LIM we want to send it all the time if lim in use
  if ((targetChgint == ChargeInterfaces::i3LIM) ||
      (targetChgint == ChargeInterfaces::Unused) ||
      (targetChgint == ChargeInterfaces::CPC) ||
      (targetChgint == ChargeInterfaces::Foccci))
    selectedChargeInt->Task200Ms();
  // and just to be thorough ...
  if (targetChgint == ChargeInterfaces::Unused)
    selectedChargeInt->Task200Ms();

  // if(opmode==MOD_CHARGE) utils::CpSpoofOutput;
  utils::CpSpoofOutput();

  Param::SetInt(Param::Day, days);
  Param::SetInt(Param::Hour, hours);
  Param::SetInt(Param::Min, minutes);
  Param::SetInt(Param::Sec, seconds);
  Param::SetInt(Param::uptime, rtc_get_counter_val());

  // A timer session keeps its remaining duration across CP/EVSE outages,
  // even after the scheduled start minute has passed. Disable remains final.
  RunACChg = ChgSet == 0 ||
             (ChgSet == 2 && acChargeTimer.Request(days, hours, minutes));

  // Local PP has priority over the selected CAN charge-port/charger PP.
  // Proximity pilot only controls AC charging.
  ProximityPilotState ppState = ProximityPilotState::Unknown;
  if (localProxPilotConfigured) {
    int ppThresh = Param::GetInt(Param::ppthresh);
    int ppValue = IOMatrix::GetAnaloguePin(IOMatrix::PILOT_PROX)->Get();
    Param::SetInt(Param::PPVal, ppValue);
    ppState = ppValue <= ppThresh ? ProximityPilotState::Plugged
                                  : ProximityPilotState::Unplugged;
  } else if (canProximityPilot != nullptr) {
    ppState = canProximityPilot->Read();
  }

  // Physical PP loss ends an active session. CP/request loss alone does not.
  // Re-arm only after five unplugged samples and a subsequent plug-in.
  ChgLck.UpdatePilot(ppState);

  if (ppState == ProximityPilotState::Plugged) {
    Param::SetInt(Param::PlugDet, 1);
  } else if (ppState == ProximityPilotState::Unplugged) {
    RunACChg = false;
    Param::SetInt(Param::PlugDet, 0);
  }

  ///////////////////////////////////////
  // Charge termination logic for AC charge
  ///////////////////////////////////////
  /*
  If we are in AC charge mode and battV >= setpoint and current is <= the
  termination setpoint, end charge and require an unplug before another AC
  session. BMS permission is enforced separately as a recoverable inhibit.
  */
  if (opmode == MOD_CHARGE && !chargeModeDC) {
    bool chargeComplete;
    if (Param::GetInt(Param::ShuntType) == ShuntTeslaHVC) {
      const auto hvc = M3HvcShunt::ReadMeasurements();
      const float chargeCurrent = ABS(hvc.currentDeciamps) / 10.0f;
      chargeComplete = hvc.linkFresh && hvc.currentFresh &&
                       hvc.LinkVoltage() >= Param::GetFloat(Param::Voltspnt) &&
                       chargeCurrent <= Param::GetFloat(Param::IdcTerm);
    } else {
      chargeComplete =
          Param::GetInt(Param::udc) >= Param::GetInt(Param::Voltspnt) &&
          Param::GetInt(Param::idc) <= Param::GetInt(Param::IdcTerm);
    }
    if (chargeComplete) {
      ChgLck.Complete();
    }
  }

  // A completed AC charge remains inhibited while the cable is connected.
  if (ChgLck.IsLocked()) {
    RunACChg = false;
    acChargeTimer.Cancel();
  }

  // Apply permission to both inputs: some chargers use ACrequest instead of
  // RunCh. A zero BMS limit must inhibit startup as well as an active charge.
  RunACChg = ChgLck.Permit(RunACChg, selectedBMS->MaxChargeCurrent());
  bool acChargeAllowed = RunACChg && opmode != MOD_RUN && !chargeModeDC;
  bool acChargeRequested = selectedCharger->ControlCharge(
      acChargeAllowed, ACrequest && acChargeAllowed);

  if (ChgSet == 2) {
    acChargeTimer.Task200Ms(
        opmode == MOD_CHARGE && acChargeAllowed && acChargeRequested &&
        ACrequest &&
        (!proxPilotConfigured || ppState == ProximityPilotState::Plugged) &&
        selectedCharger->ChargingAvailable());
    if (!acChargeTimer.Active()) {
      RunACChg = false;
      acChargeAllowed = false;
      selectedCharger->ControlCharge(false, false);
    }
  }
  Param::SetInt(Param::ChgT, acChargeTimer.MinutesRemaining());

  ChgLck.ObserveRequest(acChargeAllowed && acChargeRequested);
  if (acChargeAllowed && acChargeRequested) {
    chargeMode = true; // AC charge mode
    Param::SetInt(Param::chgtyp, AC);
  } else if (!chargeModeDC) {
    Param::SetInt(Param::chgtyp, OFF);
    chargeMode = false; // no charge mode
  }
  // end check

  if (opmode == MOD_RUN) {
    // Preserve the legacy reset only for installations without local or CAN
    // proximity pilot. Otherwise require a confirmed unplug/reconnect.
    if (!proxPilotConfigured) {
      ChgLck.Restore(AcChargeSession::Idle, false);
    }

    // Brake Vac Sensor
    if (Param::GetInt(Param::GPA1Func) == IOMatrix::VAC_SENSOR ||
        Param::GetInt(Param::GPA2Func) == IOMatrix::VAC_SENSOR) {
      int brkVacThresh = Param::GetInt(Param::BrkVacThresh);
      int BrkVacHyst = Param::GetInt(Param::BrkVacHyst);

      int brkVacVal = IOMatrix::GetAnaloguePin(IOMatrix::VAC_SENSOR)->Get();
      Param::SetInt(Param::BrkVacVal, brkVacVal);

      // if brkVacThresh > BrkVacHyst then sensor reads higher with more vacuum
      // else other way round
      if (brkVacThresh > BrkVacHyst) {
        // enable pump
        if (brkVacVal > brkVacThresh) {
          IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Clear();
        } else if (brkVacVal < BrkVacHyst) {
          IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Set();
        }
      } else {
        // enable pump
        if (brkVacVal < brkVacThresh) {
          IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Clear();
        } else if (brkVacVal > BrkVacHyst) {
          IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Set();
        }
      }
    }
  } else {
    // IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Clear();
  }

  SetPersistentAcSessionState(proxPilotConfigured ? ChgLck.GetState()
                                                : AcChargeSession::Idle);
  maintainer12V.Task200Ms(opmode);
  preheater.Task200Ms(opmode, hours, minutes);
}

static void CheckIsaSocReset(void) {
  // Leaving charge mode rearms the reset for the next charging session.
  if (Param::GetInt(Param::opmode) != MOD_CHARGE) {
    isaSocQualifyTicks = 0;
    isaSocResetIssued = false;
    return;
  }

  if (Param::GetInt(Param::IsaSocReset) != 1) {
    isaSocQualifyTicks = 0;
    return;
  }

  const int shuntType = Param::GetInt(Param::ShuntType);
  if ((shuntType != 1 && shuntType != 4) || !utils::UdcFresh() ||
      !utils::IdcFresh() || isaSocResetIssued) {
    isaSocQualifyTicks = 0;
    return;
  }

  // Match UdcFresh() (ISA CAN 0x522) to the voltage being checked.
  // udc2 comes from CAN 0x523 and has no corresponding freshness check.
  const float voltage = Param::GetFloat(Param::udc);
  float current = Param::GetFloat(Param::idc);
  if (current < 0)
    current = -current;

  if (voltage < Param::GetFloat(Param::IsaFullVolt) ||
      current > Param::GetFloat(Param::IsaFullCurrent)) {
    isaSocQualifyTicks = 0;
    return;
  }

  const uint16_t requiredTicks =
      (uint16_t)(Param::GetInt(Param::IsaFullDelay) * 10);
  if (isaSocQualifyTicks < requiredTicks)
    ++isaSocQualifyTicks;
  if (isaSocQualifyTicks < requiredTicks)
    return;

  isaSocResetIssued = true;
  ISA::RESTART(canInterface[Param::GetInt(Param::ShuntCan)]);
  // Keep IsaSocReset enabled; exiting charge mode rearms the next session.
  isaSocQualifyTicks = 0;
}

static void Ms100Task(void) {
  DigIo::led_out.Toggle();
  iwdg_reset();
  utils::MeasurementWatchdogTask100Ms();
  const int shuntType = Param::GetInt(Param::ShuntType);
  if (shuntType == ShuntTeslaHVC)
    M3HvcShunt::Tick100Ms();
  float cpuLoad = scheduler->GetCpuLoad() / 10.0f;
  Param::SetFloat(Param::cpuload, cpuLoad);
  Param::SetInt(Param::lasterr, ErrorMessage::GetLastError());
  int opmode = Param::GetInt(Param::opmode);
  utils::SelectDirection(selectedVehicle, selectedShifter);
  CheckIsaSocReset();

  if (shuntType != 0 && shuntType != ShuntTeslaHVC) {
    utils::CalcSOC();
  }

  Param::SetInt(Param::cruisestt, selectedVehicle->GetCruiseState());
  Param::SetFloat(Param::FrontRearBal, selectedVehicle->GetFrontRearBalance());

  utils::ProcessCruiseControlButtons();

  selectedInverter->Task100Ms();
  selectedVehicle->Task100Ms();
  selectedCharger->Task100Ms();
  selectedBMS->Task100Ms();
  selectedDCDC->Task100Ms();
  selectedShifter->Task100Ms();
  selectedHeater->Task100Ms();
  canMap->SendAll();
  canSdo->TriggerTimeout(100);

  if (OutlanderCAN == true) {
    OutlanderHeartBeat::Task100Ms();
  }

  // Setting reverse light
  if (Param::GetInt(Param::dir) < 0) {
    IOMatrix::GetPinOut(IOMatrix::REVERSELIGHT)->Set();
  } else {
    IOMatrix::GetPinOut(IOMatrix::REVERSELIGHT)->Clear();
  }

  // Setting Run light
  if (opmode == MOD_RUN) {
    IOMatrix::GetPinOut(IOMatrix::RUNINDICATION)->Set();
  } else {
    IOMatrix::GetPinOut(IOMatrix::RUNINDICATION)->Clear();
  }
  // end lights

  Param::SetFloat(
      Param::tmphs,
      selectedInverter
          ->GetInverterTemperature()); // send inverter temp to web interface
  Param::SetFloat(
      Param::tmpm,
      selectedInverter
          ->GetMotorTemperature()); // send motor temp to web interface
  Param::SetFloat(
      Param::InvStat,
      selectedInverter
          ->GetInverterState()); // update inverter status on web interface
  Param::SetFloat(
      Param::INVudc,
      selectedInverter->GetInverterVoltage()); // display inverter derived dc
                                               // link voltage on web interface

  Param::SetInt(Param::T15Stat, selectedVehicle->Ready());

  // Needs to move to shunt handling
  int32_t IsaTemp = ISA::Temperature;
  Param::SetInt(Param::tmpaux, IsaTemp);
  // end need to move

  // Charge interface logic
  if (targetChgint == ChargeInterfaces::i3LIM ||
      targetChgint == ChargeInterfaces::Foccci || chargeModeDC)
    selectedChargeInt
        ->Task100Ms(); // send the 100ms task request for the lim all the time
                       // and for others if in DC charge mode

  if (selectedChargeInt->DCFCRequest(RunDCChg) ||
      (RunDCChg && ExtHVreq)) // Request DC fast charge via the charge
                              // interface or permitted external input
  {
    // Here we receive a valid DCFC startup request.
    if (opmode != MOD_RUN)
      chargeMode = true; // set charge mode to true to bring up hv
    chargeModeDC = true; // DC charge mode on
  } else if (chargeModeDC) {
    Param::SetInt(Param::chgtyp, OFF);
    chargeMode = false;   // no charge mode
    chargeModeDC = false; // DC charge mode off
  }

  if (!chargeModeDC) // Request to run ac charge from the interface (e.g. LIM)
                     // if we are NOT in DC charge mode.
  {
    ACrequest = selectedChargeInt->ACRequest(RunACChg);
  }
  // End charge interface logic

  // Reading HeatReq inpput
  if (IOMatrix::GetPinIn(IOMatrix::HEATREQ) !=
      &DigIo::dummypin) // digital input has priority, check if used
  {
    Param::SetInt(Param::HeatReq, IOMatrix::GetPinIn(IOMatrix::HEATREQ)->Get());
  } else if (Param::GetInt(Param::GPA1Func) == IOMatrix::HEATER_POT ||
             Param::GetInt(Param::GPA2Func) ==
                 IOMatrix::HEATER_POT) // check if Anolgue Heater input used
  {
    int htrPotVal = IOMatrix::GetAnaloguePin(IOMatrix::HEATER_POT)
                        ->Get(); // Get input value
    Param::SetInt(Param::HtPotVal, htrPotVal);

    if (Param::GetInt(Param::HeatPotDir) == 2 ||
        Param::GetInt(Param::HeatPotDir) ==
            3) // If higher then threshold is HEAT ON
    {

      if (htrPotVal >
          Param::GetInt(Param::HeatPotOn)) // if value is above threshold
      {
        if (Param::GetInt(Param::HeatPotDir) == 3)
          Param::SetInt(
              Param::HeatPercnt,
              utils::change(htrPotVal, Param::GetInt(Param::HeatPotOn),
                            Param::GetInt(Param::HeatPotFull), 0,
                            100));        // map threshold to 0 and full to 100
        Param::SetInt(Param::HeatReq, 1); // On
      } else {
        Param::SetInt(Param::HeatReq, 0); // Off
      }
    } else if (Param::GetInt(Param::HeatPotDir) == 0 ||
               Param::GetInt(Param::HeatPotDir) ==
                   1) // If higher then threshold is HEAT ON
    {
      if (htrPotVal <
          Param::GetInt(Param::HeatPotOn)) // if value is below threshold
      {
        if (Param::GetInt(Param::HeatPotDir) == 1)
          Param::SetInt(
              Param::HeatPercnt,
              utils::change(htrPotVal, Param::GetInt(Param::HeatPotOn),
                            Param::GetInt(Param::HeatPotFull), 0,
                            100));        // map threshold to 100 and full to 0
        Param::SetInt(Param::HeatReq, 1); // On
      } else {
        Param::SetInt(Param::HeatReq, 0); // Of
      }
    }
  }

  // Reading HVrequest inpput
  if (IOMatrix::GetPinIn(IOMatrix::HVREQ) != &DigIo::dummypin) {
    ExtHVreq = IOMatrix::GetPinIn(IOMatrix::HVREQ)
                   ->Get(); // Read IO pin to determine if there is an external
                            // HV request
    if (ExtHVreq)
      Param::SetInt(Param::chgtyp, DCEXT);
  }

  DigiPot::SetPot1Step(); // just for dev
  DigiPot::SetPot2Step(); // just for dev

  // Reading HVIL input
  if (IOMatrix::GetPinIn(IOMatrix::HVIL) != &DigIo::dummypin) {
    CheckHVIL = IOMatrix::GetPinIn(IOMatrix::HVIL)->Get();
    if (CheckHVIL > 0) {
      HVILok = 1;
    } else {
      HVILok = 0;
      ErrorMessage::Post(ERR_HVILERR);
    }
  } else {
    HVILok = 1;
  }

  // Cooling Fan Control//
  if (opmode == MOD_CHARGE || opmode == MOD_RUN) {
    float tempTemp =
        MAX(Param::GetFloat(Param::tmphs), Param::GetFloat(Param::ChgTemp));

    if (Param::GetFloat(Param::FanTemp) < tempTemp) {
      IOMatrix::GetPinOut(IOMatrix::COOLINGFAN)->Set(); // Coolant Fan On
    } else if ((Param::GetFloat(Param::FanTemp) - 5) > tempTemp) {
      IOMatrix::GetPinOut(IOMatrix::COOLINGFAN)->Clear(); // Coolant Fan Off
    }
  } else {
    IOMatrix::GetPinOut(IOMatrix::COOLINGFAN)->Clear(); // Coolant Fan Off
  }

  // ShiftLock Out output
  if (opmode == MOD_RUN && Param::GetInt(Param::ShiftLock) == 1) {
    IOMatrix::GetPinOut(IOMatrix::SHIFTLOCKNO)->Set(); // Shift Lock Out On
  } else {
    IOMatrix::GetPinOut(IOMatrix::SHIFTLOCKNO)->Clear(); // Shift Lock Out Off
  }
}

static void ControlCabHeater(int opmode) {
  // Only run heater in run mode if enabled or timer set, also run is mode is
  // preheat What about charge mode and timer mode?
  if ((opmode == MOD_RUN && Param::GetInt(Param::Control) >= 1) ||
      opmode == MOD_PREHEAT) {
    IOMatrix::GetPinOut(IOMatrix::HEATERENABLE)
        ->Set(); // Heater enable and coolant pump on
    selectedHeater->SetTargetTemperature(50); // TODO: Currently does nothing
    selectedHeater->SetPower(Param::GetInt(Param::HeatPwr),
                             Param::GetBool(Param::HeatReq));
  } else {
    IOMatrix::GetPinOut(IOMatrix::HEATERENABLE)
        ->Clear(); // Disable heater and coolant pump
    selectedHeater->SetPower(0, 0);
  }
}

static void ClearPrechargeFailAuxOutputs() {
  IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Clear();
  IOMatrix::GetPinOut(IOMatrix::COOLINGFAN)->Clear();
  IOMatrix::GetPinOut(IOMatrix::RUNINDICATION)->Clear();
  IOMatrix::GetPinOut(IOMatrix::SHIFTLOCKNO)->Clear();
  IOMatrix::GetPinOut(IOMatrix::PREHEATOUT)->Clear();
  IOMatrix::GetPinOut(IOMatrix::BRAKEVACPUMP)->Clear();
  IOMatrix::GetPinOut(IOMatrix::HEATERENABLE)->Clear();
  IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Clear();
}

static void ClearPrechargeFailLoads() {
  ClearPrechargeFailAuxOutputs();
  DigIo::inv_out.Clear();
}

static void Ms10Task(void) {
  static uint32_t vehicleStartTime = 0;

  int16_t previousSpeed = Param::GetInt(Param::speed);
  int16_t speed = 0;
  float torquePercent = 0;
  int opmode = Param::GetInt(Param::opmode);
  int stt = STAT_NONE;
  int requestedDirection = Param::GetInt(Param::dir);
  int rollingDirection = 0;

  const bool usingHvc = Param::GetInt(Param::ShuntType) == ShuntTeslaHVC;
  const auto hvc = usingHvc ? M3HvcShunt::ReadMeasurements()
                            : M3HvcShunt::Measurements{};
  const float hvcPackMinimum = usingHvc ? Param::GetFloat(Param::udcmin) : 0;
  if (usingHvc)
    M3HvcShunt::PublishMeasurements(hvc, hvcPackMinimum);

  ErrorMessage::SetTime(rtc_get_counter_val());

  selectedChargeInt->Task10Ms();

  if (Param::GetInt(Param::opmode) == MOD_RUN) //!!!THROTTLE CODE HERE//
  {
    if (usingHvc && (!hvc.linkFresh || !hvc.currentFresh)) {
      // Stale HVC measurements cannot enforce drive or regen limits.
      utils::displayThrottle();
      Throttle::RampThrottle(0);
      Param::SetFloat(Param::potnom, 0);
    } else {
      torquePercent = utils::ProcessThrottle(ABS(previousSpeed));
    }

    // When requesting regen we need to be careful. If the car is not rolling
    // in the same direction as the selected gear, we will actually accelerate!
    // Exclude openinverter here because that has its own regen logic

    if (torquePercent < 0 &&
        Param::GetInt(Param::Inverter) != InvModes::OpenI) {
      if (Param::GetInt(Param::reversemotor) == 0) {
        rollingDirection = previousSpeed >= 0 ? 1 : -1;
      } else {
        rollingDirection = previousSpeed >= 0 ? -1 : 1;
      }
      // When rolling backward while in forward gear, apply POSITIVE torque to
      // slow down backward motion Vice versa when in reverse gear and rolling
      // forward.
      if (rollingDirection != requestedDirection) {
        torquePercent = -torquePercent;
      }
    }

    if (selectedBMS == &BMSTeslaHVC) {
      torquePercent = BMSTeslaHVC.LimitDischargeTorque(
          torquePercent, Param::GetFloat(Param::idc), utils::IdcFresh());
    }

    torquePercent *= requestedDirection; // torque requests invert when reverse
                                         // direction is selected

    selectedInverter->Task10Ms();
  } else {
    utils::displayThrottle(); // just displays pot and pot2 when not in run mode
                              // to allow throttle cal
  }

  selectedInverter->SetTorque(torquePercent);

  if (Param::GetInt(Param::potnom) < Param::GetInt(Param::RegenBrakeLight)) {
    // enable Brake Light Ouput
    IOMatrix::GetPinOut(IOMatrix::BRAKELIGHT)->Set();
  } else {
    IOMatrix::GetPinOut(IOMatrix::BRAKELIGHT)->Clear();
  }

  // speed = ABS(selectedInverter->GetMotorSpeed());//set motor rpm on interface
  // NO ABS allowed on speed as we need to know direction
  speed = selectedInverter->GetMotorSpeed(); // set motor rpm on interface

  Param::SetInt(Param::speed, speed);
  utils::GetDigInputs(canInterface[Param::GetInt(Param::InverterCan)]);

  if (opmode == MOD_RUN ||
      opmode == MOD_CHARGE) // only set rev counter when in RUN or CHARGE
  {
    selectedVehicle->SetRevCounter(
        ABS(speed)); // ABS allowed here to keep number from rolling over.
  }
  selectedVehicle->SetTemperatureGauge(Param::GetFloat(Param::tmphs));
  selectedVehicle->Task10Ms();
  selectedDCDC->Task10Ms();
  selectedShifter->Task10Ms();
  if (opmode == MOD_CHARGE) {
    selectedCharger->Task10Ms();
  } else if (Param::GetInt(Param::chargemodes) == ChargeModes::Leaf_PDM) {
    selectedCharger->Task10Ms();
  }
  if (opmode == MOD_RUN)
    Param::SetInt(Param::canctr,
                  (Param::GetInt(Param::canctr) + 1) &
                      0xF); // Update the OI can counter in RUN mode only

  //////////////////////////////////////////////////
  //            MODE CONTROL SECTION              //
  //////////////////////////////////////////////////
  const float udc = utils::ProcessUdc(speed, !usingHvc || hvc.linkFresh);
  const float udcLimit = Param::GetFloat(Param::udclim);
  const bool prechargeVoltageReady =
      usingHvc ? rlyDly == 0 && hvc.PrechargeReady(hvcPackMinimum, udcLimit)
               : udc >= Param::GetFloat(Param::udcsw);
  stt |= Param::GetInt(Param::pot) <= Param::GetInt(Param::potmin)
             ? STAT_NONE
             : STAT_POTPRESSED;
  stt |= prechargeVoltageReady ? STAT_NONE : STAT_UDCBELOWUDCSW;
  stt |= udc < udcLimit ? STAT_NONE : STAT_UDCLIM;
  Param::SetInt(Param::status, stt);

  bool prechargeRequestActive =
      (StartSig || chargeMode || preheater.GetRunPreHeat() ||
       maintainer12V.GetRunMaintainer()) &&
      (!initbyStart || selectedVehicle->Ready()) &&
      (!initbyCharge || chargeMode) &&
      (!preheater.GetInitByPreHeat() || preheater.GetRunPreHeat()) &&
      (!maintainer12V.GetInitByMaintainer() ||
       maintainer12V.GetRunMaintainer());
  bool prechargeValid =
      (prechargeMinTime == 0) &&
      (stt & (STAT_POTPRESSED | STAT_UDCBELOWUDCSW | STAT_UDCLIM)) == 0;

  switch (opmode) {
  case MOD_OFF:
    initbyStart = false;
    initbyCharge = false;
    preheater.SetInitByPreHeat(false);
    maintainer12V.SetInitByMaintainer(false);

    DigIo::inv_out.Clear();                              // inverter power off
    IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Clear(); // Coolant pump off if
                                                         // used
    IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Clear();
    dcswDelay = DCSW_DELAY;
    dcswCommanded = false;
    hvactiveDelay = HVACTIVE_DELAY;
    hvactiveCommanded = false;
    coolantPumpDelay = COOLANT_PUMP_DELAY;
    prechargeFailNegDelay = PRECHARGE_FAIL_NEG_DELAY;
    Param::SetInt(
        Param::dir,
        0); // shift to park/neutral on shutdown regardless of shifter pos
    selectedVehicle->DashOff();

    StartSig = false; // reset for next time

    if (rlyDly != 0) {
      rlyDly--; // here we are going to pause to allow system shut down before
                // opening HV contactors
      selectedCharger->Off(); // send message to charger to shut down
    }
    if (rlyDly == 0) {
      DigIo::dcsw_out.Clear();
      IOMatrix::GetPinOut(IOMatrix::NEGCONTACTOR)
          ->Clear(); // Negative contactors off if used
      DigIo::prec_out.Clear();
    }

    if (Param::GetInt(Param::pot) < Param::GetInt(Param::potmin)) {
      if (selectedVehicle->Start() && selectedVehicle->Ready() &&
          (HVILok > 0)) {
        StartSig = true;
        opmode = MOD_PRECHARGE; // proceed to precharge if 1)throttle not
                                // pressed , 2)ign on , 3)start signal rx, 4) HV
                                // IL input is grounded if selected.
        rlyDly = 25;            // Recharge sequence timer
        vehicleStartTime = rtc_get_counter_val();
        initbyStart = true;
      }
    }
    if (chargeMode) {
      opmode = MOD_PRECHARGE; // proceed to precharge if charge requested.
      rlyDly = 25;            // Recharge sequence timer
      vehicleStartTime = rtc_get_counter_val();
      initbyCharge = true;
    }
    if (preheater.GetRunPreHeat()) {
      opmode = MOD_PRECHARGE; // proceed to precharge if charge requested.
      rlyDly = 25;            // Recharge sequence timer
      vehicleStartTime = rtc_get_counter_val();
      preheater.SetInitByPreHeat(true);
    }
    if (maintainer12V.GetRunMaintainer()) {
      opmode = MOD_PRECHARGE;
      rlyDly = 25;
      vehicleStartTime = rtc_get_counter_val();
      maintainer12V.SetInitByMaintainer(true);
    }
    Param::SetInt(Param::opmode, opmode);
    break;

  case MOD_PRECHARGE: {
    if (!chargeMode) {
      if (selectedInverter != &openInv)
        DigIo::inv_out.Set(); // inverter power on but not if we are in charge
                              // mode and not if OI
    } else if (((Param::GetInt(Param::ShuntType) == 0) &&
                selectedInverter == &leafInv) ||
               ((Param::GetInt(Param::ShuntType) == 1 ||
                 Param::GetInt(Param::ShuntType) == 4) &&
                selectedInverter != &openInv)) {
      // Keep IGN on while charging when an ISA shunt is selected, except when
      // OpenInverter is selected. Shunt 0 + Leaf still uses inverter voltage.
      DigIo::inv_out.Set();
    }
    IOMatrix::GetPinOut(IOMatrix::NEGCONTACTOR)->Set();
    const bool startPrechargeRelay = rlyDly == 1;
    if (rlyDly != 0)
      rlyDly--; // here we are going to pause before energising precharge to
                // prevent too many contactors pulling amps at the same time
    if (rlyDly == 0) {
      DigIo::prec_out.Set(); // commence precharge
      // Accept the next voltage pair after commanding the precharge relay.
      if (usingHvc && startPrechargeRelay)
        M3HvcShunt::ResetVoltage();
    }
    if (prechargeMinTime != 0)
      prechargeMinTime--; // 1 second minimum precharge time
    if (!prechargeValid || !prechargeRequestActive) {
      dcswDelay = DCSW_DELAY;
      dcswCommanded = false;
      hvactiveDelay = HVACTIVE_DELAY;
      hvactiveCommanded = false;
      coolantPumpDelay = COOLANT_PUMP_DELAY;
      ClearPrechargeFailAuxOutputs();
      DigIo::dcsw_out.Clear();
    } else if (!dcswCommanded) {
      DigIo::dcsw_out.Clear();
      IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Clear();
      IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Clear();

      if (dcswDelay != 0)
        dcswDelay--; // Keep precharge valid for 250 ms before setting DCSW.

      if (dcswDelay == 0) {
        DigIo::dcsw_out.Set();
        dcswCommanded = true;
        hvactiveDelay = HVACTIVE_DELAY;
      }
    } else if (!hvactiveCommanded) {
      DigIo::dcsw_out.Set();
      IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Clear();
      IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Clear();

      if (hvactiveDelay != 0)
        hvactiveDelay--; // DCSW must be on for 10 ms before HVACTIVE.

      if (hvactiveDelay == 0) {
        IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Set();
        hvactiveCommanded = true;
        coolantPumpDelay = COOLANT_PUMP_DELAY;
      }
    } else {
      DigIo::dcsw_out.Set();
      IOMatrix::GetPinOut(IOMatrix::HVACTIVE)->Set();

      if (coolantPumpDelay != 0)
        coolantPumpDelay--;

      if (coolantPumpDelay == 0) {
        IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Set();

        if (StartSig) {
          opmode = MOD_RUN;
          StartSig = false; // reset for next time
        } else if (chargeMode) {
          opmode = MOD_CHARGE;
        } else if (preheater.GetRunPreHeat()) {
          opmode = MOD_PREHEAT;
        } else if (maintainer12V.GetRunMaintainer()) {
          opmode = MOD_MAINTAIN;
          Param::SetInt(Param::maintainWakeups,
                        Param::GetInt(Param::maintainWakeups) + 1);
        }
        Param::SetInt(Param::TorqDerate, 0); // clear torque derate reason
      } else {
        IOMatrix::GetPinOut(IOMatrix::COOLANTPUMP)->Clear();
      }
    }
    if (initbyCharge && !chargeMode)
      opmode = MOD_OFF; // These two statements catch a precharge hang from
                        // either start mode or run mode.
    if (initbyStart && !selectedVehicle->Ready())
      opmode = MOD_OFF;
    if (preheater.GetInitByPreHeat() && !preheater.GetRunPreHeat())
      opmode = MOD_OFF;
    if (maintainer12V.GetInitByMaintainer() &&
        !maintainer12V.GetRunMaintainer())
      opmode = MOD_OFF;

    const bool prechargeVoltageFailed =
        usingHvc ? !prechargeVoltageReady : udc < Param::GetInt(Param::udcsw);
    if (prechargeVoltageFailed &&
        rtc_get_counter_val() > (vehicleStartTime + PRECHARGE_TIMEOUT)) {
      ClearPrechargeFailLoads();
      DigIo::dcsw_out.Clear();
      DigIo::prec_out.Clear();
      prechargeFailNegDelay = PRECHARGE_FAIL_NEG_DELAY;
      ErrorMessage::Post(ERR_PRECHARGE);
      if (maintainer12V.GetInitByMaintainer())
        maintainer12V.CancelMaintainer();
      opmode = MOD_PCHFAIL;
    }
    Param::SetInt(Param::opmode, opmode);
    break;
  }

  case MOD_PCHFAIL: {
    StartSig = false;
    ClearPrechargeFailLoads();
    dcswDelay = DCSW_DELAY;
    dcswCommanded = false;
    hvactiveDelay = HVACTIVE_DELAY;
    hvactiveCommanded = false;
    coolantPumpDelay = COOLANT_PUMP_DELAY;
    DigIo::dcsw_out.Clear();
    DigIo::prec_out.Clear();

    if (prechargeFailNegDelay != 0)
      prechargeFailNegDelay--;

    if (prechargeFailNegDelay == 0)
      IOMatrix::GetPinOut(IOMatrix::NEGCONTACTOR)->Clear();

    bool prechargeFailRequestReleased =
        (initbyCharge && !chargeMode) ||
        (initbyStart && !selectedVehicle->Ready()) ||
        (preheater.GetInitByPreHeat() && !preheater.GetRunPreHeat()) ||
        maintainer12V.GetInitByMaintainer();

    if (prechargeFailNegDelay == 0 && prechargeFailRequestReleased)
      opmode = MOD_OFF;
    Param::SetInt(Param::opmode, opmode);
    break;
  }

  case MOD_CHARGE:
    ErrorMessage::UnpostAll();
    if (!chargeMode) {
      opmode = MOD_OFF;
      rlyDly = 300; // Recharge sequence timer for delayed shutdown
    }
    Param::SetInt(Param::opmode, opmode);
    break;

  case MOD_RUN:
    DigIo::inv_out.Set(); // inverter power on
    Param::SetInt(Param::opmode, MOD_RUN);
    ErrorMessage::UnpostAll();
    if (!selectedVehicle->Ready()) {
      opmode = MOD_OFF;
      rlyDly = 300; // Recharge sequence timer for delayed shutdown
    }
    Param::SetInt(Param::opmode, opmode);
    break;

  case MOD_MAINTAIN:
    if (selectedVehicle->Start() && selectedVehicle->Ready())
      maintainer12V.CancelMaintainer();
    maintainer12V.Ms10Task();
    if (!maintainer12V.GetRunMaintainer())
      rlyDly = 300;
    break;

  case MOD_PREHEAT:
    preheater.Ms10Task();

    if (!preheater.GetRunPreHeat()) {
      rlyDly = 300; // Recharge sequence timer for delayed shutdown
    }
    break;
  }

  ControlCabHeater(opmode);
  if (Param::GetInt(Param::ShuntType) == 2)
    SBOX::ControlContactors(
        opmode, dcswCommanded,
        canInterface[Param::GetInt(Param::ShuntCan)]); // BMW contactor box

  if (Param::GetInt(Param::ShuntType) == 3)
    VWBOX::ControlContactors(
        opmode, dcswCommanded,
        canInterface[Param::GetInt(Param::ShuntCan)]); // VW contactor box
}

static void Ms1Task(void) {
  selectedInverter->Task1Ms();
  selectedVehicle->Task1Ms();
  selectedCharger->Task1Ms();
  selectedChargeInt->Task1Ms();
  selectedShifter->Task1Ms();
  selectedDCDC->Task1Ms();
}

/////////////////////////////////////////////////////////////////////////////////////////////////////////////////
static void UpdateInv() {
  selectedInverter->DeInit();
  switch (Param::GetInt(Param::Inverter)) {
  case InvModes::NoInv:
    selectedInverter = &NoInverter;
    break;
  case InvModes::Leaf_Gen1:
    selectedInverter = &leafInv;
    break;
  case InvModes::GS450H:
    selectedInverter = &gs450Inverter;
    gs450Inverter.SetGS450H();
    break;
  case InvModes::GS300H:
    selectedInverter = &gs450Inverter;
    gs450Inverter.SetGS300H();
    break;
  case InvModes::Prius_Gen3:
    selectedInverter = &gs450Inverter;
    gs450Inverter.SetPrius();
    break;
  case InvModes::Outlander:
    selectedInverter = &outlanderInv;
    OutlanderCAN = true;
    break;
  case InvModes::OpenI:
    selectedInverter = &openInv;
    break;
  case InvModes::RearOutlander:
    selectedInverter = &rearoutlanderInv;
    OutlanderCAN = true;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateVehicle() {
  switch (Param::GetInt(Param::Vehicle)) {
  case vehicles::None:
    selectedVehicle = &VehicleNone;
    break;
  case vehicles::vBMW_E39:
    selectedVehicle = &e39Vehicle;
    e39Vehicle.SetE46(false);
    break;
  case vehicles::vBMW_E46:
    selectedVehicle = &e39Vehicle;
    e39Vehicle.SetE46(true);
    break;
  case vehicles::vBMW_E65:
    selectedVehicle = &e65Vehicle;
    break;
  case vehicles::vVAG:
    selectedVehicle = &vagVehicle;
    break;
  case vehicles::vSUBARU:
    selectedVehicle = &subaruVehicle;
    break;
  case vehicles::vBMW_E31:
    selectedVehicle = &e31Vehicle;
    break;
  case vehicles::Classic:
    selectedVehicle = &classVehicle;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateCharger() {
  selectedCharger->DeInit();
  switch (Param::GetInt(Param::chargemodes)) {
  case ChargeModes::Off:
    chargeMode = false;
    selectedCharger = &nochg;
    break;
  case ChargeModes::EXT_DIGI:
    selectedCharger = &chgdigi;
    break;
  case ChargeModes::Volt_Ampera:
    selectedCharger = &ampChg;
    break;
  case ChargeModes::Leaf_PDM:
    selectedCharger = &chargerPDM;
    break;
  case ChargeModes::TeslaOI:
    selectedCharger = &ChargerTesla;
    break;
  case ChargeModes::Out_lander:
    selectedCharger = &outChg;
    OutlanderCAN = true;
    break;
  case ChargeModes::Elcon:
    selectedCharger = &ChargerElcon;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateChargeInt() {
  selectedChargeInt->DeInit();
  switch (Param::GetInt(Param::interface)) {
  case ChargeInterfaces::Unused:
    selectedChargeInt = &UnUsed;
    break;
  case ChargeInterfaces::Chademo:
    selectedChargeInt = &chademoFC;
    break;
  case ChargeInterfaces::i3LIM:
    selectedChargeInt = &LIMFC;
    break;
  case ChargeInterfaces::CPC:
    selectedChargeInt = &CPCcan;
    break;
  case ChargeInterfaces::Foccci:
    selectedChargeInt = &Focccican;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateHeater() {
  selectedHeater->DeInit();
  switch (Param::GetInt(Param::Heater)) {
  case HeatType::Noheater:
    selectedHeater = &Heaternone;
    break;
  case HeatType::AmpHeater:
    selectedHeater = &amperaHeater;
    break;
  case HeatType::VWCoolant:
    selectedHeater = &heaterCoolantVW;
    heaterCoolantVW.SetLinInterface(lin);
    break;
  case HeatType::VWAir:
    selectedHeater = &heaterAirVW;
    heaterAirVW.SetLinInterface(lin);
    break;
  case HeatType::MGCoolant:
    selectedHeater = &heaterCoolantMG;
    break;
  case HeatType::OutlanderHeater:
    selectedHeater = &outlanderCanHeater;
    OutlanderCAN = true;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateBMS() {
  selectedBMS->DeInit();
  switch (Param::GetInt(Param::BMS_Mode)) {
  case BMSModes::BMSModeSimpBMS:
    selectedBMS = &BMSsimp;
    break;
  case BMSModes::BMSModeLeafBMS:
    selectedBMS = &BMSleaf;
    break;
  case BMSModes::BMSModeDaisychainSingleBMS:
  case BMSModes::BMSModeDaisychainDualBMS:
    selectedBMS = &BMSdaisychain;
    break;
  case BMSModes::BMSRenaultKangoo33BMS:
    selectedBMS = &BMSRenaultKangoo33;
    break;
  case BMSModes::BMSModeTeslaHVC:
    selectedBMS = &BMSTeslaHVC;
    break;
  default:
    // Default to no BMS
    selectedBMS = &BMSnone;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateDCDC() {
  selectedDCDC->DeInit();
  switch (Param::GetInt(Param::DCdc_Type)) {
  case DCDCModes::NoDCDC:
    selectedDCDC = &DCDCnone;
    break;

  case DCDCModes::TeslaG2:
    selectedDCDC = &DCDCTesla;
    break;

  case DCDCModes::DCDCElcon:
    selectedDCDC = &ElconDC;
    break;

  default:
    // Default to no DCDC
    selectedDCDC = &DCDCnone;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

static void UpdateShifter() {

  switch (Param::GetInt(Param::GearLvr)) {
  case ShifterModes::NoShifter:
    selectedShifter = &shifterNone;
    break;

  case ShifterModes::BMWF30:
    selectedShifter = &F30GearLever;
    break;

  case ShifterModes::JLRG1:
    selectedShifter = &JLRG1shift;
    break;

  case ShifterModes::JLRG2:
    selectedShifter = &JLRG2shift;
    break;

  case ShifterModes::BMWE65:
    selectedShifter = &E65GearLever;
    break;

  default:
    // Default to no shifter
    selectedShifter = &shifterNone;
    break;
  }
  // This will call SetCanFilters() via the Clear Callback
  canInterface[0]->ClearUserMessages();
  canInterface[1]->ClearUserMessages();
}

// Whenever the user clears mapped can messages or changes the
// CAN interface of a device, this will be called by the CanHardware module
static void SetCanFilters() {
  CanHardware *inverter_can = canInterface[Param::GetInt(Param::InverterCan)];
  CanHardware *vehicle_can = canInterface[Param::GetInt(Param::VehicleCan)];
  CanHardware *shunt_can = canInterface[Param::GetInt(Param::ShuntCan)];
  CanHardware *lim_can = canInterface[Param::GetInt(Param::LimCan)];
  CanHardware *charger_can = canInterface[Param::GetInt(Param::ChargerCan)];
  CanHardware *bms_can = canInterface[Param::GetInt(Param::BMSCan)];
  CanHardware *obd2_can = canInterface[Param::GetInt(Param::OBD2Can)];
  CanHardware *dcdc_can = canInterface[Param::GetInt(Param::DCDCCan)];
  CanHardware *heater_can = canInterface[Param::GetInt(Param::HeaterCan)];

  selectedInverter->SetCanInterface(inverter_can);
  selectedVehicle->SetCanInterface(vehicle_can);
  selectedCharger->SetCanInterface(charger_can);
  selectedChargeInt->SetCanInterface(lim_can);
  selectedBMS->SetCanInterface(bms_can);
  selectedDCDC->SetCanInterface(dcdc_can);
  selectedShifter->SetCanInterface(vehicle_can);
  canOBD2.SetCanInterface(obd2_can);
  selectedHeater->SetCanInterface(heater_can);

  if (Param::GetInt(Param::ShuntType) == 1 ||
      Param::GetInt(Param::ShuntType) == 4)
    ISA::RegisterCanMessages(shunt_can); // select isa shunt
  if (Param::GetInt(Param::ShuntType) == 2)
    SBOX::RegisterCanMessages(shunt_can); // select bmw sbox
  if (Param::GetInt(Param::ShuntType) == 3)
    VWBOX::RegisterCanMessages(shunt_can); // select vw sbox
  if (Param::GetInt(Param::ShuntType) == ShuntTeslaHVC)
    M3HvcShunt::RegisterCanMessages(shunt_can);

  canInterface[1]->RegisterUserMessage(0x601); // CanSDO
  canInterface[0]->RegisterUserMessage(0x601); // CanSDO
}

void Param::Change(Param::PARAM_NUM paramNum) {
  // This function is called when the user changes a parameter
  switch (paramNum) {
  case Param::Inverter:
    UpdateInv();
    break;
  case Param::Vehicle:
    UpdateVehicle();
    break;
  case Param::chargemodes:
    UpdateCharger();
    break;
  case Param::interface:
    UpdateChargeInt();
    break;
  case Param::Heater:
    UpdateHeater();
    break;
  case Param::BMS_Mode:
    UpdateBMS();
    break;
  case Param::BMSCan:
    UpdateBMS();
    break;
  case Param::DCdc_Type:
    UpdateDCDC();
    break;
  case Param::GearLvr:
    UpdateShifter();
    break;
  case Param::ShuntType:
  case Param::ShuntCan:
    M3HvcShunt::Reset();
    [[fallthrough]];
  case Param::InverterCan:
  case Param::VehicleCan:
  case Param::LimCan:
  case Param::ChargerCan:
    canInterface[0]->ClearUserMessages();
    canInterface[1]->ClearUserMessages();
    break;
  case Param::CAN3Speed:
    CANSPI_Initialize(); // init the MCP25625 on CAN3
    CANSPI_ENRx_IRQ();   // init CAN3 Rx IRQ
    break;
  case Param::Tim3_Presc:
  case Param::Tim3_Period:
  case Param::Tim3_1_OC:
  case Param::Tim3_2_OC:
  case Param::Tim3_3_OC:
  case Param::PWM1Func:
  case Param::PWM2Func:
  case Param::PWM3Func:
    tim3_setup();
    break;
  case Param::CP_PWM:
    // timer_set_oc_value(TIM3, TIM_OC3,
    // (Param::GetInt(Param::CP_PWM)*66)-16);//No duty set here
    break;
  default:
    break;
  }

  if (Param::GetInt(Param::reversemotor) != 0) {
    if (Param::GetInt(Param::Inverter) == InvModes::RearOutlander) {

    } else {
      Param::SetInt(Param::reversemotor, 0);
    }
  }

  Throttle::potmin[0] = Param::GetInt(Param::potmin);
  Throttle::potmax[0] = Param::GetInt(Param::potmax);
  Throttle::potmin[1] = Param::GetInt(Param::pot2min);
  Throttle::potmax[1] = Param::GetInt(Param::pot2max);
  Throttle::regenRpm = Param::GetFloat(Param::regenrpm);
  Throttle::regenendRpm = Param::GetFloat(Param::regenendrpm);
  Throttle::ThrotRpmFilt = Param::GetFloat(Param::throtrpmfilt);
  if (Throttle::regenRpm < Throttle::regenendRpm) {
    Throttle::regenRpm = 1500;
    Throttle::regenendRpm = 100;
    Param::SetFloat(Param::regenrpm, 1500);
    Param::SetFloat(Param::regenendrpm, 100);
  }
  Throttle::regenmax = Param::GetFloat(Param::regenmax);
  Throttle::throtmax = Param::GetFloat(Param::throtmax);
  Throttle::throtmin = Param::GetFloat(Param::throtmin);
  Throttle::throtdead = Param::GetFloat(Param::throtdead);
  // Throttle::idcmin = Param::GetFloat(Param::idcmin); //Make them dynamic so
  // code section can impact Throttle::idcmax = Param::GetFloat(Param::idcmax);
  // Throttle::udcmin = Param::GetFloat(Param::udcmin);
  // Throttle::udcmax = Param::GetFloat(Param::udclim);
  Throttle::speedLimit = Param::GetInt(Param::revlim);
  Throttle::regenRamp = Param::GetFloat(Param::regenramp);
  Throttle::throttleRamp = Param::GetFloat(Param::throtramp);
  Throttle::throtmaxRev = Param::GetFloat(throtmaxRev);
  Throttle::regenBrake = Param::GetFloat(Param::regenBrake);

  targetCharger = static_cast<ChargeModes>(
      Param::GetInt(Param::chargemodes)); // get charger setting from menu
  targetChgint = static_cast<ChargeInterfaces>(
      Param::GetInt(Param::interface)); // get interface setting from menu
  if (ChgSet == 1) {
    seconds = Param::GetInt(Param::Set_Sec); // only update these params if
                                             // charge command is set to disable
    minutes = Param::GetInt(Param::Set_Min);
    hours = Param::GetInt(Param::Set_Hour);
    days = Param::GetInt(Param::Set_Day);
  }
  ChgSet = Param::GetInt(Param::Chgctrl); // 0=enable,1=disable,2=timer.
  acChargeTimer.Configure(ChgSet == 2, GetInt(Param::Chg_Hrs),
                          GetInt(Param::Chg_Min), GetInt(Param::Chg_Dur));
  IOMatrix::AssignFromParams();
  IOMatrix::AssignFromParamsAnalogue();

  maintainer12V.ParamsChange();
  preheater.ParamsChange();
}

static bool CanCallback(uint32_t id, uint32_t data[2]) {
  switch (id) {
  case 0x7DF:
    canOBD2.DecodeCAN(id, data);
    break;

  default:
    if (Param::GetInt(Param::ShuntType) == 1 ||
        Param::GetInt(Param::ShuntType) == 4)
      ISA::DecodeCAN(id, data);
    if (Param::GetInt(Param::ShuntType) == 2)
      SBOX::DecodeCAN(id, data);
    if (Param::GetInt(Param::ShuntType) == 3)
      VWBOX::DecodeCAN(id, data);
    selectedInverter->DecodeCAN(id, data);
    selectedVehicle->DecodeCAN(id, data);
    selectedCharger->DecodeCAN(id, data);
    selectedChargeInt->DecodeCAN(id, data);
    selectedBMS->DecodeCAN(id, (uint8_t *)data);
    selectedDCDC->DecodeCAN(id, (uint8_t *)data);
    selectedShifter->DecodeCAN(id, data);
    selectedHeater->DecodeCAN(id, data);
    break;
  }
  return false;
}

template <can_devices Bus>
static bool CanCallbackOnBus(uint32_t id, uint32_t data[2], uint8_t dlc) {
  if (Param::GetInt(Param::BMS_Mode) == BMSModeTeslaHVC &&
      Param::GetInt(Param::BMSCan) == Bus) {
    BMSTeslaHVC.Receive(id, reinterpret_cast<const uint8_t *>(data), dlc);
  }
  if (Param::GetInt(Param::ShuntType) == ShuntTeslaHVC &&
      Param::GetInt(Param::ShuntCan) == Bus) {
    M3HvcShunt::Receive(id, reinterpret_cast<const uint8_t *>(data), dlc);
  }
  return CanCallback(id, data);
}

static void ConfigureVariantIO() {
  ANA_IN_CONFIGURE(ANA_IN_LIST);
  DIG_IO_CONFIGURE(DIG_IO_LIST);

  AnaIn::Start();
}

extern "C" void tim4_isr(void) { scheduler->Run(); }

extern "C" void exti15_10_isr(void) // CAN3 MCP25625 interruppt
{
  uCAN_MSG rxMessage;
  uint32_t canData[2];
  if (CANSPI_receive(&rxMessage)) {
    canData[0] = (rxMessage.frame.data0 | rxMessage.frame.data1 << 8 |
                  rxMessage.frame.data2 << 16 | rxMessage.frame.data3 << 24);
    canData[1] = (rxMessage.frame.data4 | rxMessage.frame.data5 << 8 |
                  rxMessage.frame.data6 << 16 | rxMessage.frame.data7 << 24);
  }
  // can cast this to uint32_t[2]. dont be an idiot! * pointer
  CANSPI_CLR_IRQ();           // Clear Rx irqs in mcp25625
  exti_reset_request(EXTI15); // clear irq
  if ((rxMessage.frame.id == 0x108) || (rxMessage.frame.id == 0x109))
    selectedChargeInt->DecodeCAN(rxMessage.frame.id, canData);
}

extern "C" void rtc_isr(void) {
  /* The interrupt flag isn't cleared by hardware, we have to do it. */
  rtc_clear_flag(RTC_SEC);

  if (++seconds >= 60) {
    ++minutes;
    seconds -= 60;
  }
  if (minutes >= 60) {
    ++hours;
    minutes -= 60;
  }
  if (hours >= 24) {
    ++days;
    hours -= 24;
  }
}

int main(void) {
  extern const TERM_CMD TermCmds[];

  clock_setup();
  rtc_setup();
  ConfigureVariantIO();
  gpio_primary_remap(AFIO_MAPR_SWJ_CFG_JTAG_OFF_SW_ON,
                     AFIO_MAPR_CAN2_REMAP |
                         AFIO_MAPR_TIM1_REMAP_FULL_REMAP); // 32f107
  usart2_setup(); // TOYOTA HYBRID INVERTER INTERFACE
  nvic_setup();
  parm_load();
  RestorePersistentAcSessionState();
  spi2_setup();
  spi3_setup();
  tim3_setup(); // For general purpose PWM output
  Param::Change(Param::PARAM_LAST);
  DigIo::inv_out.Clear(); // inverter power off during bootup
  DigIo::mcp_sby.Clear(); // enable can3

  DigIo::CANEN.Set();//enable can1 on V1.3 HW
  DigIo::CANSBY.Set();


  Terminal t(USART3, TermCmds, false, true, !Param::GetBool(Param::UseRS232));
  //   FunctionPointerCallback canCb(CanCallback, SetCanFilters);
  Stm32Can c(CAN1, CanHardware::Baud500);
  Stm32Can c2(CAN2, CanHardware::Baud500, true);
  FunctionPointerCallback cb(CanCallbackOnBus<CAN_DEV1>, SetCanFilters);
  FunctionPointerCallback cb2(CanCallbackOnBus<CAN_DEV2>, SetCanFilters);
  Stm32Can *CanMapDev = &c;
  if (Param::GetInt(Param::CanMapCan) == 0) {
    CanMapDev = &c;
  } else {
    CanMapDev = &c2;
  }
  CanMap cm(CanMapDev);
  CanSdo sdo(&c, &cm);
  sdo.SetNodeId(3); // id 3 for vcu?
  // Set up CAN 1 callback and messages to listen for
  //  c.AddReceiveCallback(&canCb);
  //  c2.AddReceiveCallback(&canCb);
  canInterface[0] = &c;
  canInterface[1] = &c2;
  c.AddCallback(&cb);
  c2.AddCallback(&cb2);
  TerminalCommands::SetCanMap(&cm);
  SdoCommands::SetCanMap(&cm);
  canMap = &cm;
  canSdo = &sdo;

  CanHardware *shunt_can = canInterface[Param::GetInt(Param::ShuntCan)];

  canOBD2.SetCanInterface(canInterface[Param::GetInt(Param::OBD2Can)]);

  CANSPI_Initialize(); // init the MCP25625 on CAN3
  CANSPI_ENRx_IRQ();   // init CAN3 Rx IRQ

  LinBus l(USART1, 19200);
  lin = &l;

  UpdateInv();
  UpdateVehicle();
  UpdateCharger();
  UpdateChargeInt();
  UpdateBMS();
  UpdateHeater();
  UpdateDCDC();
  UpdateShifter();

  Stm32Scheduler s(TIM4); // We never exit main so it's ok to put it on stack
  scheduler = &s;

  s.AddTask(Ms1Task, 1);
  s.AddTask(Ms10Task, 10);
  s.AddTask(Ms100Task, 100);
  s.AddTask(Ms200Task, 200);

  if (Param::GetInt(Param::IsaInit) == 1)
    ISA::initialize(shunt_can); // only call this once if a new sensor is
                                // fitted.

  Param::SetInt(Param::version, 4);      // backward compatibility
  Param::SetInt(Param::opmode, MOD_OFF); // always off at startup

  while (1) {
    char c = 0;
    CanSdo::SdoFrame *sdoFrame = sdo.GetPendingUserspaceSdo();
    t.Run();
    if (sdo.GetPrintRequest() == PRINT_JSON) {
      TerminalCommands::PrintParamsJson(&sdo, &c);
    }
    if (0 != sdoFrame) {
      SdoCommands::ProcessStandardCommands(sdoFrame);

      sdo.SendSdoReply(sdoFrame);
    }
  }

  return 0;
}
