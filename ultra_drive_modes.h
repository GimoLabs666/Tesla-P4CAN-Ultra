#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Pro Kickdown & Track Modes (Features 1, 5, 6)
//
// Pro Kickdown Algorithm (solves lag, mid-overtake jerk & false triggers):
//   1) Dual Trigger (Depth + Rapid Stomp dP/dt):
//      - Static depth: pedal >= kdThreshold (default 75%, range 50..95%)
//      - Rapid stomp (optional, default ON): pedal >= 45% AND jumped by
//        >= kdRateDelta (default 25%) within 220 ms -> triggers 200 ms earlier
//        so overtaking has zero "Chill lag".
//   2) Anti-Jerk Hysteresis Sustain:
//      - Once ACTIVE, stays locked as long as pedal >= sustainPct (30%),
//        continuously refreshing the hold timer so slight throttle modulation
//        mid-overtake NEVER drops back to Chill!
//      - Only starts exit countdown (kdHoldSec, default 3 s) once pedal drops
//        below 30%, releasing seamlessly at low torque with zero jerk.
//   3) Triple Safety Interlocks:
//      - D gear only (0x118 DI_gear == 4)
//      - Minimum speed gate (default >= 10 km/h, 0x257 DBC-verified -40 offset)
//      - Instant release on Brake press (0x145 / 0x39D verified decoders + 0x118
//        DI_brakePedalState) or AP engagement.
//   4) Instant Preemptive Burst on P4_BODY 0x334 (UI_powertrainControl):
//      - Uses the exact verified Tesla 0x334 format (bits 5..6 pedal map:
//        0=Chill, 1=Sport/Standard, 2=Performance/Boost; bits 52..55 rolling
//        counter; byte 7 additive checksum via teslaAdditiveChecksumPure).
//      - Caches stock 0x334 template; on trigger fires 3 frames at 20 ms
//        spacing immediately via ultraDriveTick(), then echoes stock 0x334.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "tesla_can_fields_pure.h"
#include "pedal_map_session_pure.h"
#include "lighting/lighting_reference_pure.h"

#define ULTRA_DRV_NS          "ultra"
#define ULTRA_DRV_KEY_KD_ON   "kdOn"
#define ULTRA_DRV_KEY_KD_THR  "kdThr"
#define ULTRA_DRV_KEY_KD_HOLD "kdHold"
#define ULTRA_DRV_KEY_KD_BST  "kdBst"
#define ULTRA_DRV_KEY_KD_RATE "kdRate"   // 0=off, 15..45% delta/200ms (default 25)
#define ULTRA_DRV_KEY_KD_MINV "kdMinV"   // min speed km/h (default 10)

static portMUX_TYPE ultraDrvMux = portMUX_INITIALIZER_UNLOCKED;

// Kickdown config (NVS persisted)
static volatile bool     uKdEnabled = false;
static volatile uint8_t  uKdThreshold = 75;   // 50..95 %
static volatile uint8_t  uKdHoldSec = 3;      // 1..15 s
static volatile bool     uKdUseBoost = false; // false=Standard/Sport(1), true=Performance/Boost(2)
static volatile uint8_t  uKdRateDelta = 25;   // 0=off, 15..45 % per 200 ms
static volatile uint8_t  uKdMinKph = 10;      // 0..40 km/h safety floor

// Kickdown runtime state
static volatile bool     uKdActive = false;
static volatile bool     uKdHolding = false;  // true while counting down below sustain
static volatile uint32_t uKdHoldStartMs = 0;
static volatile uint8_t  uKdPedalPct = 0;
static volatile uint8_t  uKdGear = 0;         // 1=P, 2=R, 3=N, 4=D
static volatile uint16_t uKdSpeedKph = 0;
static volatile bool     uKdBrakePressed = false;
static volatile uint32_t uKdBrakeMs = 0;
static volatile uint32_t uKdTriggers = 0;
static volatile uint8_t  uKdLastTriggerKind = 0; // 0=none, 1=depth, 2=rate

// 220 ms pedal history ring for dP/dt stomp detection (8 samples)
struct UltraPedalSample { uint32_t ms; uint8_t pct; };
static UltraPedalSample  uPedalHist[8] = {};
static uint8_t           uPedalHistIdx = 0;

// Cached stock 0x334 template on P4_BODY for instant preemptive burst on trigger
static uint8_t           u334Tpl[8] = {};
static volatile uint8_t  u334TplDlc = 0;
static volatile uint32_t u334TplMs = 0;
static uint8_t           u334LastTx[8] = {};
static volatile uint32_t u334LastTxMs = 0;
static volatile uint8_t  u334Counter = 0;
static volatile uint8_t  uKdPreemptLeft = 0;
static volatile uint32_t uKdPreemptLastMs = 0;

// Session-only track/offroad/boost (never persisted for safety)
static volatile bool     uOffroadOn = false;
static volatile bool     uEspOffOn = false;
static volatile bool     uBoostOn = false;
static volatile uint8_t  u2b6Burst = 0;
static volatile uint32_t uDrvTxOk = 0;
static volatile uint32_t uDrvTxFail = 0;

static void ultraDriveLoad() {
  Preferences p;
  if (!p.begin(ULTRA_DRV_NS, true)) return;
  const bool on = p.getBool(ULTRA_DRV_KEY_KD_ON, false);
  uint8_t thr = p.getUChar(ULTRA_DRV_KEY_KD_THR, 75);
  uint8_t hold = p.getUChar(ULTRA_DRV_KEY_KD_HOLD, 3);
  const bool bst = p.getBool(ULTRA_DRV_KEY_KD_BST, false);
  uint8_t rate = p.getUChar(ULTRA_DRV_KEY_KD_RATE, 25);
  uint8_t minV = p.getUChar(ULTRA_DRV_KEY_KD_MINV, 10);
  p.end();
  if (thr < 50) thr = 50; else if (thr > 95) thr = 95;
  if (hold < 1) hold = 1; else if (hold > 15) hold = 15;
  if (rate != 0 && rate < 15) rate = 15; else if (rate > 45) rate = 45;
  if (minV > 40) minV = 40;
  portENTER_CRITICAL(&ultraDrvMux);
  uKdEnabled = on;
  uKdThreshold = thr;
  uKdHoldSec = hold;
  uKdUseBoost = bst;
  uKdRateDelta = rate;
  uKdMinKph = minV;
  portEXIT_CRITICAL(&ultraDrvMux);
}

static bool ultraDriveSaveKickdown(bool on, uint8_t thr, uint8_t hold, bool bst,
                                   uint8_t rate, uint8_t minV) {
  if (thr < 50) thr = 50; else if (thr > 95) thr = 95;
  if (hold < 1) hold = 1; else if (hold > 15) hold = 15;
  if (rate != 0 && rate < 15) rate = 15; else if (rate > 45) rate = 45;
  if (minV > 40) minV = 40;
  Preferences p;
  if (!p.begin(ULTRA_DRV_NS, false)) return false;
  bool ok = p.putBool(ULTRA_DRV_KEY_KD_ON, on) == sizeof(bool) &&
            p.putUChar(ULTRA_DRV_KEY_KD_THR, thr) == 1 &&
            p.putUChar(ULTRA_DRV_KEY_KD_HOLD, hold) == 1 &&
            p.putBool(ULTRA_DRV_KEY_KD_BST, bst) == sizeof(bool) &&
            p.putUChar(ULTRA_DRV_KEY_KD_RATE, rate) == 1 &&
            p.putUChar(ULTRA_DRV_KEY_KD_MINV, minV) == 1;
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraDrvMux);
    uKdEnabled = on;
    uKdThreshold = thr;
    uKdHoldSec = hold;
    uKdUseBoost = bst;
    uKdRateDelta = rate;
    uKdMinKph = minV;
    if (!on) { uKdActive = false; uKdHolding = false; uKdPreemptLeft = 0; }
    portEXIT_CRITICAL(&ultraDrvMux);
  }
  return ok;
}

static void ultraDriveSetModes(int offroad, int espOff, int boost) {
  portENTER_CRITICAL(&ultraDrvMux);
  if (offroad >= 0) {
    uOffroadOn = (offroad != 0);
    if (uOffroadOn) uEspOffOn = false;
    u2b6Burst = 0;
  }
  if (espOff >= 0) {
    uEspOffOn = (espOff != 0);
    if (uEspOffOn) uOffroadOn = false;
    u2b6Burst = 0;
  }
  if (boost >= 0) {
    uBoostOn = (boost != 0);
  }
  portEXIT_CRITICAL(&ultraDrvMux);
}

static void ultraDriveSend334(const uint8_t *tpl, uint8_t dlc, bool forceBoost, uint32_t epoch) {
  if (!tpl || dlc != 8u) return;
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_BODY; // VehicleBus (CAN1) on both Standard 3/Y and Model Y L
    out.can_id = 0x334u;
    out.can_dlc = 8u;
    memcpy(out.data, tpl, 8u);
    // Exact verified UI_powertrainControl 0x334 layout (vehicle_logic.h:1805):
    //   bits 5..6   = UI_pedalMap (0=Chill, 1=Sport/Standard, 2=Performance/Boost)
    //   bits 52..55 = 4-bit rolling counter
    //   byte 7      = teslaAdditiveChecksumPure(0x334, data)
    const uint8_t targetRaw = forceBoost ? PEDAL_MAP_RAW_PERFORMANCE : PEDAL_MAP_RAW_SPORT;
    out.data[0] = (uint8_t)((out.data[0] & 0x9Fu) | ((targetRaw & 0x03u) << 5));
    portENTER_CRITICAL(&ultraDrvMux);
    const uint8_t nextCtr = (uint8_t)((u334Counter + 1u) & 0x0Fu);
    u334Counter = nextCtr;
    portEXIT_CRITICAL(&ultraDrvMux);
    out.data[6] = (uint8_t)((out.data[6] & 0x0Fu) | (nextCtr << 4));
    out.data[7] = 0u;
    out.data[7] = teslaAdditiveChecksumPure(0x334u, out.data);
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) {
      const uint32_t txNow = (uint32_t)millis();
      portENTER_CRITICAL(&ultraDrvMux);
      memcpy(u334LastTx, out.data, 8u);
      u334LastTxMs = txNow ? txNow : 1u;
      uDrvTxOk++;
      portEXIT_CRITICAL(&ultraDrvMux);
    } else {
      uDrvTxFail++;
    }
  }
  xSemaphoreGive(canTxBarrierMutex);
}

static void ultraDriveObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                              const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || dlc < 3u) return;

  // Verified brake pedal detection on P4_CHASSIS (0x145 ESP_status, 0x39D IBST_status)
  if (bus == P4_CHASSIS && ((id == 0x39Du && dlc == 5u) || (id == 0x145u && dlc == 8u))) {
    const LightingBrakeSignalPure sig = (id == 0x145u)
        ? lightingDecodeBrake145Pure(data, dlc)
        : lightingDecodeBrake39DPure(data, dlc);
    portENTER_CRITICAL(&ultraDrvMux);
    uKdBrakePressed = sig.brake;
    uKdBrakeMs = ms;
    if (sig.brake && uKdActive) {
      uKdActive = false;
      uKdHolding = false;
      uKdPreemptLeft = 0;
    }
    portEXIT_CRITICAL(&ultraDrvMux);
    return;
  }

  // 0x257 ID257DIspeed on P4_BODY / P4_PARTY: DI_vehicleSpeed 12|12@1+ (0.08, -40)
  if ((bus == P4_BODY || bus == P4_PARTY) && id == 0x257u && dlc >= 4u) {
    const uint16_t raw = (uint16_t)(((data[1] >> 4) & 0x0Fu) | ((uint16_t)data[2] << 4));
    if (raw >= 0xFFFu) return; // SNA
    int32_t kphX100 = (int32_t)raw * 8 - 4000;
    if (kphX100 < 0) kphX100 = 0;
    const uint16_t kph = (uint16_t)((kphX100 + 50) / 100);
    if (kph <= 350u) {
      portENTER_CRITICAL(&ultraDrvMux);
      uKdSpeedKph = kph;
      portEXIT_CRITICAL(&ultraDrvMux);
    }
    return;
  }

  // 0x118 ID118DriveSystemStatus on P4_BODY / P4_CHASSIS:
  //   DI_brakePedalState : 19|2@1+ (1=ON)
  //   DI_gear            : 21|3@1+ (1=P, 2=R, 3=N, 4=D; 0=INVALID, 7=SNA)
  //   DI_accelPedalPos   : 32|8@1+ (0.4%, 255=SNA)
  if ((bus == P4_BODY || bus == P4_CHASSIS) && id == 0x118u && dlc == 8u) {
    const uint8_t gear = (uint8_t)((data[2] >> 5) & 0x07u);
    if (gear == 0u || gear == 7u || data[4] == 255u) return;
    const bool brk118 = (((data[2] >> 3) & 0x03u) == 1u);
    const uint16_t pctRaw = (uint16_t)((uint16_t)data[4] * 4u + 5u) / 10u;
    const uint8_t pct = pctRaw > 100u ? 100u : (uint8_t)pctRaw;

    portENTER_CRITICAL(&stateMux);
    const bool apOn = gateAPActive;
    portEXIT_CRITICAL(&stateMux);

    portENTER_CRITICAL(&ultraDrvMux);
    uKdGear = gear;
    uKdPedalPct = pct;

    // Record pedal sample every >= 35 ms into 8-slot history (~280 ms window)
    const uint8_t prevIdx = (uint8_t)((uPedalHistIdx + 7u) & 7u);
    if (uPedalHist[prevIdx].ms == 0 || (uint32_t)(ms - uPedalHist[prevIdx].ms) >= 35u) {
      uPedalHist[uPedalHistIdx] = {ms, pct};
      uPedalHistIdx = (uint8_t)((uPedalHistIdx + 1u) & 7u);
    }

    // Compute max pedal jump within last 220 ms for rapid stomp detection
    uint8_t minRecent = pct;
    for (uint8_t i = 0; i < 8u; ++i) {
      if (uPedalHist[i].ms != 0 && (uint32_t)(ms - uPedalHist[i].ms) <= 220u) {
        if (uPedalHist[i].pct < minRecent) minRecent = uPedalHist[i].pct;
      }
    }
    const uint8_t delta200 = pct >= minRecent ? (uint8_t)(pct - minRecent) : 0u;
    const bool brakeActive = brk118 || (uKdBrakePressed && (uint32_t)(ms - uKdBrakeMs) <= 500u);

    if (!uKdEnabled || gear != 4u || apOn || brakeActive) {
      uKdActive = false;
      uKdHolding = false;
      uKdPreemptLeft = 0;
    } else {
      const bool depthHit = pct >= uKdThreshold;
      const bool rateHit = (uKdRateDelta > 0u) && (pct >= 45u) && (delta200 >= uKdRateDelta);
      const bool speedOk = uKdSpeedKph >= uKdMinKph;
      if (!uKdActive) {
        if (speedOk && (depthHit || rateHit)) {
          uKdActive = true;
          uKdHolding = false;
          uKdTriggers++;
          uKdLastTriggerKind = depthHit ? 1u : 2u;
          uKdPreemptLeft = 3u; // fire 3 immediate preemptive 0x334 frames
          uKdPreemptLastMs = 0;
        }
      } else {
        // Hysteresis sustain: keep active seamlessly while pedal >= 30%
        const uint8_t sustainPct = uKdThreshold > 45u ? 30u : 20u;
        if (pct >= sustainPct) {
          uKdHolding = false;
        } else {
          if (!uKdHolding) {
            uKdHolding = true;
            uKdHoldStartMs = ms;
          } else if ((uint32_t)(ms - uKdHoldStartMs) >= (uint32_t)uKdHoldSec * 1000u) {
            uKdActive = false;
            uKdHolding = false;
          }
        }
      }
    }
    portEXIT_CRITICAL(&ultraDrvMux);
    return;
  }

  // 0x2B6 Off-Road / ESP Off echo on CHASSIS (3 rounds x 2 frames)
  if (bus == P4_CHASSIS && id == 0x2B6u && dlc >= 3u) {
    portENTER_CRITICAL(&ultraDrvMux);
    const bool off = uOffroadOn, esp = uEspOffOn;
    const uint8_t burst = u2b6Burst;
    portEXIT_CRITICAL(&ultraDrvMux);
    if ((!off && !esp) || burst >= 3u) return;
    if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
    if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
        epoch != 0u && epoch == canTxBarrierState.epoch &&
        (bus != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
      CanFrame out = {};
      out.bus = P4_CHASSIS;
      out.can_id = 0x2B6u;
      out.can_dlc = dlc;
      memcpy(out.data, data, dlc);
      out.data[0] = off ? 0x60u : 0x46u;
      out.data[1] = 0x00u;
      out.data[2] = 0x00u;
      const esp_err_t e1 = p4CanSendFrame(&out);
      const esp_err_t e2 = p4CanSendFrame(&out);
      if (e1 == ESP_OK || e2 == ESP_OK) {
        uDrvTxOk += (e1 == ESP_OK ? 1u : 0u) + (e2 == ESP_OK ? 1u : 0u);
        portENTER_CRITICAL(&ultraDrvMux);
        if (u2b6Burst < 3u) u2b6Burst++;
        portEXIT_CRITICAL(&ultraDrvMux);
      } else {
        uDrvTxFail++;
      }
    }
    xSemaphoreGive(canTxBarrierMutex);
    return;
  }

  // 0x334 UI_powertrainControl on P4_BODY: validate checksum, ignore own echo,
  // cache stock template, and echo patched frame while Kickdown or Boost is active.
  if (bus == P4_BODY && id == 0x334u && dlc == 8u) {
    if (data[7] != teslaAdditiveChecksumPure(0x334u, data)) return;
    portENTER_CRITICAL(&ultraDrvMux);
    const bool isEcho = (u334LastTxMs != 0u && (uint32_t)(ms - u334LastTxMs) <= 120u &&
                         memcmp(data, u334LastTx, 6u) == 0);
    if (!isEcho) {
      memcpy(u334Tpl, data, 8u);
      u334TplDlc = 8u;
      u334TplMs = ms;
      u334Counter = (uint8_t)((data[6] >> 4) & 0x0Fu);
    }
    const bool boost = uBoostOn;
    const bool kd = uKdEnabled && uKdActive;
    const bool kdBoost = uKdUseBoost;
    portEXIT_CRITICAL(&ultraDrvMux);
    if (isEcho || (!boost && !kd)) return;
    // Never fight AP Drive Profile or active Summon on 0x334
    portENTER_CRITICAL(&stateMux);
    const bool apOrSummon = gateAPActive || gateSummoning;
    portEXIT_CRITICAL(&stateMux);
    if (apOrSummon) return;
    ultraDriveSend334(data, 8u, boost || kdBoost, epoch);
  }
}

// Called from CAN-B service loop: fires immediate 20 ms preemptive burst on trigger
static void ultraDriveTick() {
  const uint32_t now = (uint32_t)millis();
  uint8_t tpl[8] = {};
  uint8_t dlc = 0;
  bool fire = false, forceBoost = false;
  portENTER_CRITICAL(&ultraDrvMux);
  if (uKdPreemptLeft > 0u && uKdActive && u334TplDlc == 8u &&
      (uint32_t)(now - u334TplMs) <= 3000u &&
      (uKdPreemptLastMs == 0u || (uint32_t)(now - uKdPreemptLastMs) >= 20u)) {
    memcpy(tpl, u334Tpl, 8u);
    dlc = 8u;
    forceBoost = uBoostOn || uKdUseBoost;
    uKdPreemptLeft--;
    uKdPreemptLastMs = now ? now : 1u;
    fire = true;
  }
  portEXIT_CRITICAL(&ultraDrvMux);
  if (fire) ultraDriveSend334(tpl, dlc, forceBoost, canTxEpochSnapshot());
}

static String ultraDriveStatsJson() {
  portENTER_CRITICAL(&ultraDrvMux);
  const bool kdOn = uKdEnabled, kdAct = uKdActive, kdHold = uKdHolding, kdBst = uKdUseBoost;
  const uint8_t thr = uKdThreshold, hold = uKdHoldSec, rate = uKdRateDelta, minV = uKdMinKph;
  const uint8_t ped = uKdPedalPct, gear = uKdGear, trigKind = uKdLastTriggerKind;
  const uint16_t kph = uKdSpeedKph;
  const uint32_t trig = uKdTriggers;
  const bool off = uOffroadOn, esp = uEspOffOn, bst = uBoostOn;
  const uint8_t b2b6 = u2b6Burst;
  portEXIT_CRITICAL(&ultraDrvMux);
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("kdEnabled", kdOn);
  jw.boolean("kdActive", kdAct);
  jw.boolean("kdHolding", kdHold);
  jw.u32("kdThreshold", thr);
  jw.u32("kdHoldSec", hold);
  jw.u32("kdRateDelta", rate);
  jw.u32("kdMinKph", minV);
  jw.boolean("kdUseBoost", kdBst);
  jw.u32("kdTriggerKind", trigKind);
  jw.u32("pedalPct", ped);
  jw.u32("speedKph", kph);
  jw.u32("gear", gear);
  jw.u32("kdTriggers", trig);
  jw.boolean("offroad", off);
  jw.boolean("espOff", esp);
  jw.boolean("boost", bst);
  jw.u32("burst2b6", b2b6);
  jw.u32("txOk", uDrvTxOk);
  jw.u32("txFail", uDrvTxFail);
  jw.finish();
  return json;
}
