#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Read-Only Battery Health / SoH Monitor (Feature 2)
//   100% passive BMS listener on P4_BODY (VehicleBus, zero CAN TX):
//     - 0x132 ID132HVBattAmpVolt:
//         BattVoltage132       : 0|16@1+  (0.01, 0) V
//         SmoothBattCurrent132 : 16|16@1- (-0.1, 0) A  (negative = discharge, positive = regen/charge)
//     - 0x292 ID292BMS_SOC:
//         SOCUI292                     : 10|10@1+ (0.1, 0) %   (exact car-screen SOC!)
//         BattBeginningOfLifeEnergy292 : 40|10@1+ (0.1, 0) kWh (factory BoL pack capacity)
//     - 0x352 ID352BMS_energyStatus (ALL 4 energy signals are 11-bit!):
//         BMS_nominalFullPackEnergy   : 0|11@1+  (0.1, 0) kWh
//         BMS_nominalEnergyRemaining  : 11|11@1+ (0.1, 0) kWh
//         BMS_expectedEnergyRemaining : 22|11@1+ (0.1, 0) kWh
//         BMS_idealEnergyRemaining    : 33|11@1+ (0.1, 0) kWh
//         BMS_energyBuffer            : 55|8@1+  (0.1, 0) kWh
//     - 0x332 ID332BattBrickMinMax:
//         Mux 0: byte2 max temp (0.5 C - 40), byte3 min temp (0.5 C - 40)
//         Mux 1: 2|12@1+ max cell (2 mV/bit), 16|12@1+ min cell (2 mV/bit)
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_BATT_NS        "ultra"
#define ULTRA_BATT_KEY_ORIG  "packX10"   // reference original pack kWh * 10 (default 600 = 60.0 kWh)

static portMUX_TYPE ultraBattMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint16_t uBattOrigKwhX10 = 600; // 60.0 kWh default (2022 M3 LFP)

static volatile bool     uBatt132Seen = false;
static volatile uint32_t uBatt132Ms = 0;
static volatile int32_t  uBattVoltMv = 0;      // mV (0x132 u16 * 10)
static volatile int32_t  uBattCurrMa = 0;      // mA (signed: - = discharge, + = charge/regen)

static volatile bool     uBatt292Seen = false;
static volatile uint32_t uBatt292Ms = 0;
static volatile uint16_t uBattSocUiX10 = 0;    // 0..1000 (0.0..100.0 % exact screen SOC)
static volatile uint16_t uBattBolKwhX10 = 0;   // 0.1 kWh factory BoL energy from BMS

static volatile bool     uBatt352Seen = false;
static volatile uint32_t uBatt352Ms = 0;
static volatile uint16_t uBattFullKwhX10 = 0;  // 0.1 kWh
static volatile uint16_t uBattRemKwhX10 = 0;   // 0.1 kWh
static volatile uint16_t uBattExpKwhX10 = 0;   // 0.1 kWh
static volatile uint16_t uBattIdealKwhX10 = 0; // 0.1 kWh
static volatile uint16_t uBattBufKwhX10 = 0;   // 0.1 kWh

static volatile bool     uBattTempSeen = false;
static volatile int16_t  uBattMaxTempX10 = 0;  // 0.1 C
static volatile int16_t  uBattMinTempX10 = 0;  // 0.1 C

static volatile bool     uBattCellSeen = false;
static volatile uint16_t uBattMaxCellMv = 0;   // mV
static volatile uint16_t uBattMinCellMv = 0;   // mV

static void ultraBatteryLoad() {
  Preferences p;
  if (!p.begin(ULTRA_BATT_NS, true)) return;
  uint16_t v = p.getUShort(ULTRA_BATT_KEY_ORIG, 600);
  p.end();
  if (v < 450 || v > 1200) v = 600;
  portENTER_CRITICAL(&ultraBattMux);
  uBattOrigKwhX10 = v;
  portEXIT_CRITICAL(&ultraBattMux);
}

static bool ultraBatterySaveOrigKwh(uint16_t kwhX10) {
  if (kwhX10 < 450 || kwhX10 > 1200) return false;
  Preferences p;
  if (!p.begin(ULTRA_BATT_NS, false)) return false;
  const bool ok = p.putUShort(ULTRA_BATT_KEY_ORIG, kwhX10) == sizeof(uint16_t);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraBattMux);
    uBattOrigKwhX10 = kwhX10;
    portEXIT_CRITICAL(&ultraBattMux);
  }
  return ok;
}

static inline double ultraBatteryComputeSocPctLocked() {
  if (uBatt292Seen) {
    return (double)uBattSocUiX10 / 10.0;
  }
  if (uBatt352Seen && uBattFullKwhX10 > 0u) {
    const double usableFull = (uBattFullKwhX10 > uBattBufKwhX10)
        ? (double)(uBattFullKwhX10 - uBattBufKwhX10)
        : (double)uBattFullKwhX10;
    const double usableRem = (uBattRemKwhX10 > uBattBufKwhX10)
        ? (double)(uBattRemKwhX10 - uBattBufKwhX10)
        : 0.0;
    double pct = (usableFull > 0.0) ? (100.0 * usableRem / usableFull) : 0.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 100.0) pct = 100.0;
    return pct;
  }
  return 0.0;
}

static void ultraBatteryObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                                const uint8_t *d, uint32_t ms) {
  // All BMS telemetry frames (0x132, 0x292, 0x352, 0x332) live strictly on
  // P4_BODY (physical CAN1 = VehicleBus on both Standard 3/Y and Model Y L).
  if (!d || bus != P4_BODY) return;

  if (id == 0x132u && dlc == 8u) {
    const uint16_t rawV = (uint16_t)d[0] | ((uint16_t)d[1] << 8);
    const int16_t rawI = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    if (rawV >= 15000u && rawV <= 55000u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattVoltMv = (int32_t)rawV * 10;
      // Model3CAN.dbc SmoothBattCurrent132 scale is -0.1 A/bit:
      //   positive raw -> discharge (negative current & power)
      //   negative raw -> regen / charging (positive current & power)
      uBattCurrMa = -(int32_t)rawI * 100;
      uBatt132Ms = ms;
      uBatt132Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x292u && dlc == 8u) {
    uint64_t raw = 0;
    for (uint8_t i = 0; i < 8u; ++i) raw |= ((uint64_t)d[i]) << (i * 8u);
    const uint16_t socUi = (uint16_t)((raw >> 10) & 0x3FFu); // 10|10 (0.1%)
    const uint16_t bol   = (uint16_t)((raw >> 40) & 0x3FFu); // 40|10 (0.1 kWh)
    if (socUi <= 1000u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattSocUiX10 = socUi;
      if (bol >= 300u && bol <= 1022u) uBattBolKwhX10 = bol;
      uBatt292Ms = ms;
      uBatt292Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x352u && dlc == 8u) {
    uint64_t raw = 0;
    for (uint8_t i = 0; i < 8u; ++i) raw |= ((uint64_t)d[i]) << (i * 8u);
    // Verified Model3CAN.dbc ID352BMS_energyStatus (11-bit fields!):
    const uint16_t full  = (uint16_t)(raw & 0x7FFu);         //  0|11 (0.1 kWh)
    const uint16_t rem   = (uint16_t)((raw >> 11) & 0x7FFu); // 11|11 (0.1 kWh)
    const uint16_t expE  = (uint16_t)((raw >> 22) & 0x7FFu); // 22|11 (0.1 kWh)
    const uint16_t ideal = (uint16_t)((raw >> 33) & 0x7FFu); // 33|11 (0.1 kWh)
    const uint16_t bufE  = (uint16_t)((raw >> 55) & 0xFFu);  // 55|8  (0.1 kWh)
    if (full > 100u && full < 1500u && rem != 0x7FFu && rem <= full + 100u) {
      portENTER_CRITICAL(&ultraBattMux);
      uBattFullKwhX10 = full;
      uBattRemKwhX10 = rem;
      if (expE != 0x7FFu) uBattExpKwhX10 = expE;
      if (ideal != 0x7FFu) uBattIdealKwhX10 = ideal;
      if (bufE != 0xFFu && bufE < full) uBattBufKwhX10 = bufE;
      uBatt352Ms = ms;
      uBatt352Seen = true;
      portEXIT_CRITICAL(&ultraBattMux);
    }
    return;
  }

  if (id == 0x332u && dlc >= 6u) {
    const uint8_t mux = d[0] & 0x03u;
    if (mux == 0u) {
      // Model 3/Y 0x332 m0: byte2 max temp, byte3 min temp (0.5 C/bit - 40 C)
      if (d[2] == 0xFFu || d[3] == 0xFFu) return;
      const int16_t tMax = (int16_t)d[2] * 5 - 400;
      const int16_t tMin = (int16_t)d[3] * 5 - 400;
      if (tMin > -400 && tMax < 900 && tMax >= tMin) {
        portENTER_CRITICAL(&ultraBattMux);
        uBattMaxTempX10 = tMax;
        uBattMinTempX10 = tMin;
        uBattTempSeen = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
    } else if (mux == 1u) {
      // Model 3/Y 0x332 m1: max/min brick voltage (2 mV/bit in bits 2..13 and 16..27)
      const uint16_t vMaxRaw = (uint16_t)(((uint16_t)d[0] >> 2) | (((uint16_t)d[1] & 0x3Fu) << 6));
      const uint16_t vMinRaw = (uint16_t)((uint16_t)d[2] | (((uint16_t)d[3] & 0x0Fu) << 8));
      const uint16_t vMaxMv = vMaxRaw * 2u;
      const uint16_t vMinMv = vMinRaw * 2u;
      if (vMaxMv >= 2000u && vMaxMv <= 4500u && vMinMv >= 2000u && vMinMv <= vMaxMv) {
        portENTER_CRITICAL(&ultraBattMux);
        uBattMaxCellMv = vMaxMv;
        uBattMinCellMv = vMinMv;
        uBattCellSeen = true;
        portEXIT_CRITICAL(&ultraBattMux);
      }
    }
  }
}

static String ultraBatteryStatsJson() {
  portENTER_CRITICAL(&ultraBattMux);
  const bool s132 = uBatt132Seen, s292 = uBatt292Seen, s352 = uBatt352Seen;
  const bool sTmp = uBattTempSeen, sCell = uBattCellSeen;
  const int32_t vMv = uBattVoltMv, iMa = uBattCurrMa;
  const uint16_t full = uBattFullKwhX10, rem = uBattRemKwhX10, ideal = uBattIdealKwhX10;
  const uint16_t bufE = uBattBufKwhX10, bol = uBattBolKwhX10, orig = uBattOrigKwhX10;
  const double socPct = ultraBatteryComputeSocPctLocked();
  const int16_t tMax = uBattMaxTempX10, tMin = uBattMinTempX10;
  const uint16_t cMax = uBattMaxCellMv, cMin = uBattMinCellMv;
  portEXIT_CRITICAL(&ultraBattMux);

  const double voltV = vMv / 1000.0;
  const double currA = iMa / 1000.0;
  const double powerKw = (voltV * currA) / 1000.0;
  const double fullKwh = full / 10.0;
  const double remKwh = rem / 10.0;
  const double origKwh = orig / 10.0;
  double sohPct = (s352 && orig > 0) ? (100.0 * full / orig) : 0.0;
  if (sohPct > 100.0) sohPct = 100.0;
  const double degPct = s352 ? (100.0 - sohPct) : 0.0;

  char buf[32];
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("hvSeen", s132);
  jw.boolean("socUiSeen", s292);
  jw.boolean("energySeen", s352);
  jw.boolean("tempSeen", sTmp);
  jw.boolean("cellSeen", sCell);
  snprintf(buf, sizeof(buf), "%.1f", voltV); jw.string("packV", buf);
  snprintf(buf, sizeof(buf), "%.1f", currA); jw.string("packA", buf);
  snprintf(buf, sizeof(buf), "%.2f", powerKw); jw.string("powerKw", buf);
  snprintf(buf, sizeof(buf), "%.1f", fullKwh); jw.string("fullKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", remKwh); jw.string("remKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", ideal / 10.0); jw.string("idealKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", bufE / 10.0); jw.string("bufferKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", bol / 10.0); jw.string("bolKwh", buf);
  snprintf(buf, sizeof(buf), "%.1f", origKwh); jw.string("origKwh", buf);
  jw.u32("origKwhX10", orig);
  snprintf(buf, sizeof(buf), "%.1f", socPct); jw.string("socPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", sohPct); jw.string("sohPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", degPct); jw.string("degPct", buf);
  snprintf(buf, sizeof(buf), "%.1f", tMax / 10.0); jw.string("maxTempC", buf);
  snprintf(buf, sizeof(buf), "%.1f", tMin / 10.0); jw.string("minTempC", buf);
  jw.u32("maxCellMv", cMax);
  jw.u32("minCellMv", cMin);
  jw.u32("deltaCellMv", cMax >= cMin ? (uint32_t)(cMax - cMin) : 0u);
  jw.finish();
  return json;
}
