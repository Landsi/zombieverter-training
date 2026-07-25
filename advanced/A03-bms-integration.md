# A03 — BMS Integration

**Track:** Advanced  
**Prerequisites:** W03 — Contactor & Precharge Circuit, C03 — Essential Parameters: First Start  
**Audience:** All levels  
**Estimated reading time:** 14 minutes

---

## Overview

The ZombieVerter does **not** implement cell-level BMS functions. It reads pack-level data from a separate BMS via CAN and enforces current limits from that BMS. This is an intentional division of labour:

- **ISA shunt** — pack-level monitoring (voltage, current, SoC). Feeds precharge logic and contactor control.
- **Cell BMS (SimpBMS, Orion, etc.)** — cell-level monitoring, balancing, per-cell protection. Sends a charge current limit and cell/pack telemetry to the VCU over CAN.
- **VCU** — reads that data, gates AC charging accordingly, and (for some charger types only — see below) derates charge current to stay within the BMS's reported limit.

---

## ISA IVT Shunt

The ISA IVT-S shunt is the recommended pack-level monitor for all ZombieVerter builds. It provides continuous measurement of voltage, current, power, and state of charge over CAN.

### What It Measures

| Measurement | Spot value |
|---|---|
| Pack voltage (U1) | `udc` |
| DC current | `idc` |
| State of charge | `SOC` |
| Instantaneous power | `power` |
| Amp-hours (coulomb count) | `AMPh` |
| Kilowatt-hours | `KWh` |

For the complete CAN message ID list, spot value mapping, and init procedure, see **W08 — ISA IVT-S Shunt: Complete Reference**.

### Permanent 12V — The Critical Rule

> **🔴 The ISA shunt must have always-on 12V — the same permanent feed as the VCU itself.**

If powered from an ignition-switched supply, the shunt loses its SoC state and UDC reading when the key is off. On the next startup, UDC reads zero → precharge fails every time.

**Rule:** ISA shunt power = always on. Same feed as VCU. Never ignition-switched.

### U1 Placement — Inverter Side of Main Contactor

The ISA shunt's U1 voltage sense wire must connect to the HV bus on the **inverter side** of the main contactor — not the battery side.

During precharge, U1 rises from 0V toward pack voltage as the inverter capacitors charge through the precharge resistor. When U1 crosses `udcsw`, the VCU closes the main contactor.

If U1 is connected to the battery side, it reads full pack voltage immediately, and the VCU tries to close the main contactor before the capacitors are charged — potentially welding the contacts on first use.

### CAN Bus

The ZombieVerter-specific IVT-S flash runs at **500 kbps** — the same as CAN1 and CAN2 on the VCU. The shunt can share either bus with other 500 kbps devices. Set `ShuntCan` to match your wiring.

> ⚠️ Stock IVT-S units default to 1 Mbps. Reflashing with the ZV-specific firmware is required before use. See W08.

### Initialisation (One-Time)

```
ShuntType = ISA
ShuntCan  = CAN1 or CAN2 (match your wiring)

→ Set IsaInit = 1 → save to flash → power cycle VCU and shunt simultaneously
→ Verify udc shows a reading in Spot Values
→ Set IsaInit = 0 → save to flash → reboot VCU
```

> ⚠️ `IsaInit` is not cleared automatically. Leaving it at 1 re-runs the full init — and resets the coulomb counter — on every boot.

If initialisation fails, power the shunt 2–3 seconds before the VCU. This allows the shunt to fully boot before the VCU attempts the init sequence.

### BMW S-BOX Alternative

Set `ShuntType = SBOX`. The BMW Safety Box provides pack voltage monitoring and HVIL (High Voltage Interlock Loop) in one unit. Popular in BMW-based builds.

---

## Cell-Level BMS Options

`BMS_Mode` selects which cell-level BMS class is active:

| `BMS_Mode` value | BMS | Notes |
|---|---|---|
| 0 | **None** | Default. No cell-level protection; `MaxChargeCurrent()` returns unlimited. |
| 1 | **SimpBMS** | Most popular. Open-source. Designed for EV conversions and supports multiple OEM cell module families — notably Tesla Model S/X, BMW i3/PHEV, VW e-Golf/GTE, Mitsubishi Outlander/i-MiEV, Chevy Volt/Ampera Gen1, and Nissan Leaf, among others. The physical module interface (UART, isoSPI, etc.) and wiring depend on which module family is used; the CAN link to the VCU — the part covered below — is the same regardless of module type. |
| 2 / 3 | **Daisychain BMS** (single/dual) | TI daisy-chain cell monitor variants. |
| 4 | **Nissan Leaf ZE1 BMS** | Salvaged from 62kWh Leaf. Native Leaf cell integration. |
| 5 | **Renault Kangoo 33 BMS** | 36-module BMS. Added V2.20A. |

`ShuntType = SBOX` (BMW Safety Box) and `ShuntType = VAG` (VW E-BOX) provide pack-level voltage monitoring and HVIL, not cell-level BMS functions — they're configured under `ShuntType`, not `BMS_Mode`, and are listed here for reference only.

---

## SimpBMS: CAN Messages and Decode (source-verified)

SimpBMS transmits; ZombieVerter listens. `SimpBMS::SetCanInterface()` registers exactly four CAN IDs, and `SimpBMS::DecodeCAN()` parses them as follows:

| CAN ID | Content | Decode |
|---|---|---|
| `0x373` | Min/max cell voltage, min/max temp | Bytes 0–1 = min cell (mV), 2–3 = max cell (mV), 4–5 = min temp (K), 6–7 = max temp (K, `−273` offset). **This is the only message that resets the BMS timeout counter** — it's the "BMS alive" heartbeat. |
| `0x351` | Charge current limit | Bytes 2–3, 0.1 A/bit |
| `0x356` | Pack voltage + current | Bytes 0–1 = voltage, 0.01 V/bit; bytes 2–3 = signed current, 0.1 A/bit |
| `0x355` | State of charge | Bytes 0–1, 1%/bit |

These four IDs (`0x351`/`0x355`/`0x356`/`0x373`) are the same set used by the common Pylontech/Victron-style battery CAN protocol spoken by many open-source and commercial BMSs — not a ZombieVerter invention. That's relevant if you're troubleshooting a CAN ID clash with another device sharing the bus (e.g. a display unit also transmitting on `0x355`/`0x356`).

> ⚠️ **No discharge current limit exists in this message set.** SimpBMS reports a charge current limit only. There is no equivalent field or parameter for BMS-driven discharge/regen limiting — discharge and regen ceilings come entirely from the fixed `idcmax`/`idcmin` throttle parameters, independent of `BMS_Mode`.

---

## Charge Gating Logic (exact)

```cpp
bool SimpBMS::ChargeAllowed() {
  if (!BMSDataValid()) return false;                                    // timeout
  if (maxCellV > Param::GetFloat(Param::BMS_VmaxLimit)) return false;   // default 4.2V
  if (minCellV < Param::GetFloat(Param::BMS_VminLimit)) return false;   // default 3.0V
  if (maxTempC > Param::GetFloat(Param::BMS_TmaxLimit)) return false;   // default 50°C
  if (minTempC < Param::GetFloat(Param::BMS_TminLimit)) return false;   // default 5°C
  if (chargeCurrentLimit < 0.5) return false;
  return true;
}

float SimpBMS::MaxChargeCurrent() {
  if (!ChargeAllowed()) return 0;
  return chargeCurrentLimit;
}
```

`BMSDataValid()` is `timeoutCounter >= 1`. The counter is set to `BMS_Timeout (sec) × 10` every time a `0x373` frame arrives, and decremented once per 100 ms tick. Default `BMS_Timeout` is 10 seconds — if SimpBMS goes quiet for that long, charging is refused outright regardless of cell state.

> 🔴 **Most common failure mode:** a wiring or `BMSCan` bus-assignment mistake that stops `0x373` from reaching the VCU will silently block all AC charging after ~10 seconds, with no cell-fault indication — `ChargeAllowed()` fails on the timeout check before it ever looks at voltage or temperature.

---

## How the Charge Limit Is Actually Used — Charger-Dependent, Not Universal

There are two distinct enforcement mechanisms in firmware, and which one applies depends on your charger hardware:

**1. Binary AC-charge cutoff — applies to every charger type.** In the main 200ms task:
```cpp
if (selectedBMS->MaxChargeCurrent() == 0) {
  RunChg = false;  // end charge
  ChgLck = true;   // lock out until next drive cycle
}
```
This checks only for exactly zero. It's a hard stop, not a proportional derate.

**2. Proportional power/current derating — only two charger classes implement this:**

| Charger | Reads `BMS_ChargeLim`? | Behaviour |
|---|---|---|
| Elcon | ✅ Yes | Computes `HVpwr = MIN(Pwrspnt, BMS_ChargeLim × udc)` every 200ms and derives the actual current setpoint sent to the charger from it. Real, continuous derating. |
| Tesla charger (OpenInverter) | ✅ Yes | Same pattern, every 100ms, clamped to a 45A hardware max. |
| Mitsubishi Outlander OBC | ❌ No | Charge current is a fixed ramp hard-clamped at 12A, entirely independent of what SimpBMS reports. |
| Nissan Leaf PDM/OBC | ❌ No | Never reads the BMS charge limit. |
| Ampera (Volt) charger | ❌ No | Stub — `ControlCharge()` always returns `false`; not wired to BMS at all. |

> ⚠️ **Builder implication:** if you're running SimpBMS with an Outlander or Leaf PDM charger, the BMS charge limit only ever triggers the binary cutoff above — it will not smoothly taper charge current as cells approach full. Only Elcon and Tesla-charger integrations get true proportional derating from SimpBMS's reported limit. This is a firmware gap specific to those charger classes, not a wiring or configuration error — don't spend time troubleshooting a "why isn't my Outlander charger tapering current" symptom on an Outlander build; it isn't supposed to.

---

## BMS Parameters (corrected — verified against `param_prj.h`)

| Parameter | Type | Default | What it does |
|---|---|---|---|
| `BMSCan` | saveable, id 89 | CAN2 | Which CAN bus the cell BMS is connected to |
| `BMS_Mode` | saveable, id 90 | 0 (Off) | Selects BMS protocol — see table above |
| `BMS_Timeout` | saveable, id 91 | 10 sec (range 1–120) | Seconds without a valid message before the BMS is considered offline |
| `BMS_VminLimit` | saveable, id 92 | 3.0 V | Per-cell minimum voltage; charging refused below this |
| `BMS_VmaxLimit` | saveable, id 93 | 4.2 V | Per-cell maximum voltage; charging refused above this |
| `BMS_TminLimit` | saveable, id 94 | 5 °C | Minimum temperature; charging refused below this |
| `BMS_TmaxLimit` | saveable, id 95 | 50 °C | Maximum temperature; charging refused above this |
| `BMS_ChargeLim` | read-only value, id 2088 | — | The decoded charge current limit — this is what Elcon/Tesla chargers actually read |
| `BMS_Vmin` / `BMS_Vmax` / `BMS_Tmin` / `BMS_Tmax` | read-only values | — | Mirrors of the decoded cell data, shown in the web UI |

> There is **no** `maxDischargeCurrent` or `maxChargeCurrent` parameter tied to the BMS path in current firmware. The only VCU-side hard ceilings on current are the general `idcmax`/`idcmin` throttle parameters, which apply regardless of `BMS_Mode` and are not derived from anything the BMS reports.

> **Set `BMSCan` correctly.** If the BMS shares a bus with the inverter, check for CAN ID conflicts between devices. The ISA shunt and cell BMS can be on the same bus — both run at 500 kbps with the ZV IVT-S flash — or on separate buses if preferred.

---

## ISA vs Cell BMS — Both Needed

The ISA shunt and a cell BMS are complementary, not interchangeable:

- The **ISA shunt** provides UDC for precharge logic and idc for power monitoring. Without it (or `ShuntType = SBOX/VAG`), precharge sequencing cannot work.
- The **cell BMS** provides per-cell voltage monitoring, temperature, balancing, and a charge current limit. Without it, you have no protection against individual cell over-voltage or thermal runaway, and no automatic AC-charge cutoff.

### `ShuntType = None` Fallback

From V2.20A, it is possible to run with `ShuntType = None` and use SimpBMS's own pack voltage/current message (`0x356`) as the pack-level feed instead of the ISA shunt — demonstrated in Damien's Mitsubishi L200 truck build using a Leaf ZE1 battery pack with integrated BMS. In this mode:

```cpp
if (Param::GetInt(Param::ShuntType) == 0) {          // No Shunt Used
  Param::SetFloat(Param::udc2, batteryVoltage);      // from SimpBMS 0x356
  Param::SetFloat(Param::udcsw, batteryVoltage - 30);
  if (BMSDataValid()) {
    Param::SetFloat(Param::idc, current);
  } else {
    Param::SetFloat(Param::idc, 0);
    Param::SetFloat(Param::udcsw, 1000);              // unreachable — blocks precharge
  }
}
```

`batteryVoltage` defaults to an impossibly high placeholder value internally until a real `0x356` message arrives — precharge simply cannot succeed until the BMS has reported a real pack voltage, and it re-arms to an unreachable threshold the instant the BMS timeout fires. This is a deliberate fail-safe, not a bug: it prevents precharge from proceeding on stale or default data.

---

*Source: openinverter.org/wiki · Damien Maguire @Evbmw · ZombieVerter firmware source (`damienmaguire/Stm32-vcu`: `src/simpbms.cpp`, `include/simpbms.h`, `include/bms.h`, `src/stm32_vcu.cpp`, `include/param_prj.h`, `src/ElconCharger.cpp`, `src/teslaCharger.cpp`, `src/outlanderCharger.cpp`, `src/NissanPDM.cpp`, `src/amperacharger.cpp`)*  
*Last verified against firmware: V2.40A*
