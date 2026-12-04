# Tesla M3 BMS

Select `BMS_Mode = 6` (`Tesla M3 BMS`) and set `BMSCan` to the CAN bus carrying
the HVC vehicle-bus messages. This option passively receives telemetry; it does
not wake the HVC, control its contactors, or replace Tesla's pack protection.
It requires a functioning HVC and battery monitoring boards broadcasting the
messages below. Model S/X and custom HVC firmware with different CAN layouts
are not covered.

| CAN ID | Signals | VCU values |
| --- | --- | --- |
| `0x332`, mux 0 | Maximum/minimum thermistor temperatures, 0.5 C/bit with -40 C offset | `BMS_Tmax`, `BMS_Tmin` |
| `0x332`, mux 1 | Maximum/minimum brick (parallel cell group) voltages, 2 mV/bit | `BMS_Vmax`, `BMS_Vmin` |
| `0x132` | Pack voltage, 0.01 V/bit; signed current, 0.1 A/bit | `udc2`, `idc`, calculated `power` |
| `0x2D2` | Maximum charge current, 14 bits at 0.1 A/bit | `BMS_ChargeLim` |
| `0x2D2` | Maximum discharge current, bits 48-61 at 0.128 A/bit | `BMS_DischargeLim` |

The decoder follows the public [Model 3 CAN definitions](https://github.com/joshwardell/model3dbc/blob/master/Model3CAN.dbc).
The cell decoding was also checked against
[Battery-Emulator's Tesla decoder](https://github.com/dalathegreat/Battery-Emulator/blob/main/Software/src/battery/TESLA-BATTERY.cpp).
It uses `0x332` for the reported voltage and temperature extremes. Its newer
firmware handling changes thermistor indices and average-temperature data;
the min/max temperature byte positions used here remain the same. It warns
that `0x312` has shared frame types, so this BMS uses `0x332` for temperature.
Battery-Emulator also decodes individual brick voltages from `0x401`: byte 0
selects the group, byte 1 marks valid entries, and bytes 2-7 carry up to three
little-endian voltages at 0.0001 V/bit. Individual brick storage is not
implemented in this VCU option.
Current uses the VCU convention: positive discharge, negative charging.
Six- and eight-byte `0x332`/`0x132` frames are supported; `0x2D2` requires
eight bytes. Frames on a different CAN bus or with an unsupported length are
ignored.

When `ShuntType = 0`, the BMS publishes pack voltage/current/power and sets
`udcsw` to pack voltage minus 20 V for a fresh pack reading above 20 V.
Pack voltage/current expire after 500 ms; the displayed readings then retain
their last values. When any shunt is selected, the BMS leaves all shunt
measurements and the precharge target to that shunt. The BMS option does not
provide inverter-side voltage or change the shunt implementation.

Charging requires both `0x332` pages and the `0x2D2` charge limit to be fresh
within `BMS_Timeout`. Each page has its own timer. Missing, expired, invalid,
or reversed min/max data inhibits charging, as do temperatures or cell
voltages outside `BMS_TminLimit`, `BMS_TmaxLimit`, `BMS_VminLimit`, and
`BMS_VmaxLimit`. A zero HVC charge limit also inhibits charging. Confirm these
limits for the installed pack. Switching away from this BMS or changing its
CAN bus clears its receive state, requiring fresh messages before charging.

The host tests cover decoding, signed current, independent timeouts, invalid
frames, configured charging limits, and preservation of shunt-owned values.
Hardware validation against the installed HVC is still required.

The discharge limit has its own validity timer using `BMS_Timeout`.
Missing, expired, zero, or unavailable (`0x3FFF`) limits block drive torque.
The VCU reduces positive torque as measured discharge current approaches
the HVC limit, while retaining the existing `idcmax` control. Current must
be fresh from the selected shunt, or from this BMS's `0x132` when no shunt
is selected. This is a torque feedback limit, not a hardware current clamp;
transient response requires vehicle validation. It does not alter regen or
the saved `idcmax` setting. Other BMS modes retain their existing behavior.
