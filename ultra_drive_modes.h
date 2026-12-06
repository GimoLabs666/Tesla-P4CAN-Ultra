#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Drive Modes Module (Features 1, 5, 6)
//   1) Kickdown: auto-switch 0x334 pedal map to Standard/Sport (or Boost)
//      when accelerator pedal (0x118 byte4) exceeds threshold in D gear.
//   5) Off-Road Assist (0x2B6: 60 00 00) & ESP Off / Drift (0x2B6: 46 00 00)
//      (non-persistent, resets to OFF on reboot; echoes real stock 0x2B6).
//   6) Boost / Ghost Override (0x334 byte0 = 0xFF, non-persistent).
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_DRV_NS          "ultra"
#define ULTRA_DRV_KEY_KD_ON   "kdOn"
#define ULTRA_DRV_KEY_KD_THR  "kdThr"
#define ULTRA_DRV_KEY_KD_HOLD "kdHold"
#define ULTRA_DRV_KEY_KD_BST  "kdBst"

static portMUX_TYPE ultraDrvMux = portMUX_INITIALIZER_UNLOCKED;

// Kickdown (NVS persisted)
static volatile bool     uKdEnabled = false;
static volatile uint8_t  uKdThreshold = 80;   // 50..98 %
static volatile uint8_t  uKdHoldSec = 4;      // 1..15 s
static volatile bool     uKdUseBoost = false; // false=Standard/Sport, true=0xFF
static volatile bool     uKdActive = false;
static volatile uint32_t uKdHoldUntilMs = 0;
static volatile uint8_t  uKdPedalPct = 0;
static volatile uint8_t  uKdGear = 0;         // 1=P, 2=R, 3=N, 4=D
static volatile uint32_t uKdTriggers = 0;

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
  uint8_t thr = p.getUChar(ULTRA_DRV_KEY_KD_THR, 80);
  uint8_t hold = p.getUChar(ULTRA_DRV_KEY_KD_HOLD, 4);
  const bool bst = p.getBool(ULTRA_DRV_KEY_KD_BST, false);
  p.end();
  if (thr < 50) thr = 50; else if (thr > 98) thr = 98;
  if (hold < 1) hold = 1; else if (hold > 15) hold = 15;
  portENTER_CRITICAL(&ultraDrvMux);
  uKdEnabled = on;
  uKdThreshold = thr;
  uKdHoldSec = hold;
  uKdUseBoost = bst;
  portEXIT_CRITICAL(&ultraDrvMux);
}

static bool ultraDriveSaveKickdown(bool on, uint8_t thr, uint8_t hold, bool bst) {
  if (thr < 50) thr = 50; else if (thr > 98) thr = 98;
  if (hold < 1) hold = 1; else if (hold > 15) hold = 15;
  Preferences p;
  if (!p.begin(ULTRA_DRV_NS, false)) return false;
  bool ok = p.putBool(ULTRA_DRV_KEY_KD_ON, on) == sizeof(bool) &&
            p.putUChar(ULTRA_DRV_KEY_KD_THR, thr) == 1 &&
            p.putUChar(ULTRA_DRV_KEY_KD_HOLD, hold) == 1 &&
            p.putBool(ULTRA_DRV_KEY_KD_BST, bst) == sizeof(bool);
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraDrvMux);
    uKdEnabled = on;
    uKdThreshold = thr;
    uKdHoldSec = hold;
    uKdUseBoost = bst;
    if (!on) { uKdActive = false; uKdHoldUntilMs = 0; }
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

static void ultraDriveObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                              const uint8_t *data, uint32_t epoch, uint32_t ms) {
  if (!data || dlc < 3u) return;

  // 0x118 DI_systemStatus: gear = (byte2 >> 5) & 7, pedal = byte4 * 0.4%
  if (id == 0x118u && dlc >= 5u) {
    const uint8_t gear = (uint8_t)((data[2] >> 5) & 0x07u);
    const uint16_t pctRaw = (uint16_t)data[4] * 4u / 10u;
    const uint8_t pct = pctRaw > 100u ? 100u : (uint8_t)pctRaw;
    portENTER_CRITICAL(&ultraDrvMux);
    uKdGear = gear;
    uKdPedalPct = pct;
    if (uKdEnabled && gear == 4u) {
      if (pct >= uKdThreshold) {
        if (!uKdActive) uKdTriggers++;
        uKdActive = true;
        uKdHoldUntilMs = ms + (uint32_t)uKdHoldSec * 1000u;
      } else if (uKdActive) {
        const uint8_t releaseThr = uKdThreshold > 15u ? (uint8_t)(uKdThreshold - 15u) : 35u;
        if (pct < releaseThr && (int32_t)(ms - uKdHoldUntilMs) >= 0) {
          uKdActive = false;
        }
      }
    } else {
      uKdActive = false;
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

  // 0x334 UI_pedalMap: Kickdown or Boost echo on CHASSIS
  if (bus == P4_CHASSIS && id == 0x334u && dlc >= 1u) {
    portENTER_CRITICAL(&ultraDrvMux);
    const bool boost = uBoostOn;
    const bool kd = uKdEnabled && uKdActive;
    const bool kdBoost = uKdUseBoost;
    portEXIT_CRITICAL(&ultraDrvMux);
    if (!boost && !kd) return;
    if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
    if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
        epoch != 0u && epoch == canTxBarrierState.epoch &&
        (bus != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
      CanFrame out = {};
      out.bus = P4_CHASSIS;
      out.can_id = 0x334u;
      out.can_dlc = dlc;
      memcpy(out.data, data, dlc);
      if (boost || kdBoost) out.data[0] = 0xFFu;
      else out.data[0] = (uint8_t)((out.data[0] & 0xFCu) | 0x01u); // Standard/Sport
      const esp_err_t err = p4CanSendFrame(&out);
      if (err == ESP_OK) uDrvTxOk++; else uDrvTxFail++;
    }
    xSemaphoreGive(canTxBarrierMutex);
  }
}

static String ultraDriveStatsJson() {
  portENTER_CRITICAL(&ultraDrvMux);
  const bool kdOn = uKdEnabled, kdAct = uKdActive, kdBst = uKdUseBoost;
  const uint8_t thr = uKdThreshold, hold = uKdHoldSec, ped = uKdPedalPct, gear = uKdGear;
  const uint32_t trig = uKdTriggers;
  const bool off = uOffroadOn, esp = uEspOffOn, bst = uBoostOn;
  const uint8_t b2b6 = u2b6Burst;
  portEXIT_CRITICAL(&ultraDrvMux);
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("kdEnabled", kdOn);
  jw.boolean("kdActive", kdAct);
  jw.u32("kdThreshold", thr);
  jw.u32("kdHoldSec", hold);
  jw.boolean("kdUseBoost", kdBst);
  jw.u32("pedalPct", ped);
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
