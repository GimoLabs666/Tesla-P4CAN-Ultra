#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Pro Kickdown & Track Modes (Features 1, 5, 6)
//
// Pro Kickdown Algorithm (solves lag, mid-overtake jerk & false triggers):
//   1) Dual Trigger (Depth + Rapid Stomp dP/dt):
//      - Static depth: pedal >= kdThreshold (default 75%, range 50..95%)
//      - Rapid stomp (optional, default ON): pedal >= 45% AND jumped by
//        >= kdRateDelta (default 25%) within 200 ms -> triggers 200 ms earlier
//        so overtaking has zero "Chill lag".
//   2) Anti-Jerk Hysteresis Sustain:
//      - Once ACTIVE, stays locked as long as pedal >= sustainPct (30%),
//        continuously refreshing the hold timer so slight throttle modulation
//        mid-overtake NEVER drops back to Chill!
//      - Only starts exit countdown (kdHoldSec, default 3 s) once pedal drops
//        below 30%, releasing seamlessly at low torque with zero jerk.
//   3) Triple Safety Interlocks:
//      - D gear only (0x118 gear == 4)
//      - Minimum speed gate (default >= 10 km/h, prevents parking-lot surge)
//      - Instant release on Brake press (0x145 / 0x39D) or AP engagement.
//   4) Instant Preemptive Burst:
//      - Caches stock 0x334 template; on trigger fires 3 frames at 20 ms
//        spacing immediately via ultraDriveTick() instead of waiting for next
//        stock 0x334 cycle, then continues echoing stock 0x334.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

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
static volatile bool     uKdUseBoost = false; // false=Standard/Sport, true=0xFF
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

// 200 ms pedal history ring for dP/dt stomp detection (8 samples)
struct UltraPedalSample { uint32_t ms; uint8_t pct; };
static UltraPedalSample  uPedalHist[8] = {};
static uint8_t           uPedalHistIdx = 0;

// Cached stock 0x334 template for instant preemptive burst on trigger
static uint8_t           u334Tpl[8] = {};
static volatile uint8_t  u334TplDlc = 0;
static volatile uint32_t u334TplMs = 0;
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
  if (!tpl || dlc < 1u || dlc > 8u) return;
  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (P4_CHASSIS != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_CHASSIS;
    out.can_id = 0x334u;
    out.can_dlc = dlc;
    memcpy(out.data, tpl, dlc);
    if (forceBoost) out.data[0] = 0xFFu;
    else out.data[0] = (uint8_t)((out.data[0] & 0xFCu) | 0x01u); // Standard/Sport
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) uDrvTxOk++; else uDrvTxFail++;
  }
  xSemaphoreGive(canTxBarrierMutex);
}

static void ultraDriveObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                              const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || dlc < 3u) return;

  // Brake pedal detection (0x39D byte0 bit2 or 0x145 brake signal) -> instant exit
  if (bus == P4_CHASSIS && ((id == 0x39Du && dlc >= 5u) || (id == 0x145u && dlc == 8u))) {
    const bool brk = (id == 0x39Du) ? ((data[0] & 0x04u) != 0) : (data[2] > 15u);
    portENTER_CRITICAL(&ultraDrvMux);
    uKdBrakePressed = brk;
    uKdBrakeMs = ms;
    if (brk && uKdActive) {
      uKdActive = false;
      uKdHolding = false;
      uKdPreemptLeft = 0;
    }
    portEXIT_CRITICAL(&ultraDrvMux);
    return;
  }

  // 0x257 UI/DI vehicle speed (12-bit 0.08 km/h at bits 12..23)
  if (id == 0x257u && dlc >= 4u) {
    const uint16_t raw = (uint16_t)((data[1] >> 4) | ((uint16_t)data[2] << 4));
    const uint16_t kph = (uint16_t)((raw * 8u) / 100u);
    if (kph <= 350u) {
      portENTER_CRITICAL(&ultraDrvMux);
      uKdSpeedKph = kph;
      portEXIT_CRITICAL(&ultraDrvMux);
    }
    return;
  }

  // 0x118 DI_systemStatus: gear = (byte2 >> 5) & 7, pedal = byte4 * 0.4%
  if (id == 0x118u && dlc >= 5u) {
    const uint8_t gear = (uint8_t)((data[2] >> 5) & 0x07u);
    const uint16_t pctRaw = (uint16_t)data[4] * 4u / 10u;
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
    const bool brakeActive = uKdBrakePressed && (uint32_t)(ms - uKdBrakeMs) <= 500u;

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

  // 0x334 UI_pedalMap: cache template + echo when Kickdown or Boost is active
  if (bus == P4_CHASSIS && id == 0x334u && dlc >= 1u && dlc <= 8u) {
    portENTER_CRITICAL(&ultraDrvMux);
    memcpy(u334Tpl, data, dlc);
    u334TplDlc = dlc;
    u334TplMs = ms;
    const bool boost = uBoostOn;
    const bool kd = uKdEnabled && uKdActive;
    const bool kdBoost = uKdUseBoost;
    portEXIT_CRITICAL(&ultraDrvMux);
    if (!boost && !kd) return;
    ultraDriveSend334(data, dlc, boost || kdBoost, epoch);
  }
}

// Called from CAN-B service loop: fires immediate 20 ms preemptive burst on trigger
static void ultraDriveTick() {
  const uint32_t now = (uint32_t)millis();
  uint8_t tpl[8] = {};
  uint8_t dlc = 0;
  bool fire = false, forceBoost = false;
  portENTER_CRITICAL(&ultraDrvMux);
  if (uKdPreemptLeft > 0u && uKdActive && u334TplDlc >= 1u &&
      (uint32_t)(now - u334TplMs) <= 3000u &&
      (uKdPreemptLastMs == 0u || (uint32_t)(now - uKdPreemptLastMs) >= 20u)) {
    memcpy(tpl, u334Tpl, u334TplDlc);
    dlc = u334TplDlc;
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
