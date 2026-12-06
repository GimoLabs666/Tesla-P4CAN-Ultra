#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Configurable High-Beam Strobe (Feature 4)
//   - BODY 0x249 (SCCM_leftStalk), 70 ms square wave (~7 Hz), CRC8 verified.
//   - 3 Trigger Modes (NVS persisted, ultra/hbStrMode):
//       0 = 短拉 + 长拉 (Default! Short pull 30..480 ms, then within 1.0 s
//           pull & hold >= 300 ms to fire!)
//           · When sec == 0 ("松手即停"): strobes while held, stops IMMEDIATELY
//             when you release the stalk (up to 30 s safety cap).
//           · When sec == 2..15 s: latches strobe for N seconds (1x pull cancels).
//       1 = 三连拉 (3 pulls within 3 s starts, 1 pull stops)
//       2 = 仅网页手动 (gestures disabled, Web UI start/stop only)
//   - Filters out our own 0x249 TX echo so strobe pulses never confuse gesture
//     detection.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "auto_blinker_pure.h"

#define ULTRA_STR_NS          "ultra"
#define ULTRA_STR_KEY_ON      "hbStrOn"
#define ULTRA_STR_KEY_MODE    "hbStrMode"   // 0=short+long, 1=triple, 2=web-only
#define ULTRA_STR_KEY_SEC     "hbStrSec"    // 0=hold-to-run / manual, 2..15 s

static portMUX_TYPE ultraStrobeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     uStrobeAuth = false;   // NVS persisted enable
static volatile uint8_t  uStrobeMode = 0;       // 0=short+long, 1=triple, 2=web-only
static volatile uint8_t  uStrobeSec = 0;        // 0=release-to-stop (mode0) / manual, 2..15s
static volatile bool     uStrobeRunning = false;
static volatile bool     uStrobeHoldToRun = false; // true when active via short+long with sec==0
static uint32_t          uStrobeStartMs = 0;
static uint32_t          uStrobeLevelMs = 0;
static uint32_t          uStrobeTxBeatMs = 0;
static bool              uStrobePullHigh = true;
static uint32_t          uStrobeGestureAtMs = 0;

static uint8_t           uStrobeTpl[4] = {0, 0, 0, 0};
static bool              uStrobeTplValid = false;
static uint32_t          uStrobeTplMs = 0;
static uint8_t           uStrobeCounter = 0;
static uint8_t           uStrobeLastTx[4] = {0, 0, 0, 0};
static uint32_t          uStrobeLastTxMs = 0;

// Human stalk state (filtered from our own TX echoes)
static bool              uStrobeHumanPull = false;
static uint32_t          uStrobePullDownMs = 0;
static uint32_t          uStrobeShortReleaseMs = 0;
static bool              uStrobeWaitLong = false;
static uint32_t          uStrobePrevPullMs = 0;
static uint8_t           uStrobePulls = 0;
static uint32_t          uStrobeWindowMs = 0;

static volatile uint32_t uStrobeTxOk = 0;
static volatile uint32_t uStrobeTxFail = 0;
static volatile uint32_t uStrobePullEdges = 0;

static void ultraStrobeLoad() {
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, true)) return;
  const bool on = p.getBool(ULTRA_STR_KEY_ON, false);
  uint8_t mode = p.getUChar(ULTRA_STR_KEY_MODE, 0);
  uint8_t sec = p.getUChar(ULTRA_STR_KEY_SEC, 0);
  p.end();
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeAuth = on;
  uStrobeMode = mode;
  uStrobeSec = sec;
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static bool ultraStrobeSave(bool auth, uint8_t mode, uint8_t sec) {
  if (mode > 2) mode = 0;
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 0;
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_STR_KEY_ON, auth) == sizeof(bool) &&
                  p.putUChar(ULTRA_STR_KEY_MODE, mode) == 1 &&
                  p.putUChar(ULTRA_STR_KEY_SEC, sec) == 1;
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraStrobeMux);
    uStrobeAuth = auth;
    uStrobeMode = mode;
    uStrobeSec = sec;
    if (!auth) {
      uStrobeRunning = false;
      uStrobeHoldToRun = false;
      uStrobePulls = 0;
      uStrobeWaitLong = false;
    }
    portEXIT_CRITICAL(&ultraStrobeMux);
  }
  return ok;
}

static void ultraStrobeSetRunning(bool run) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  if (run) {
    uStrobeRunning = true;
    uStrobeHoldToRun = false;
    uStrobePullHigh = true;
    uStrobeStartMs = now ? now : 1u;
    uStrobeLevelMs = 0;
    uStrobeGestureAtMs = 0;
    uStrobePulls = 0;
    uStrobeWaitLong = false;
  } else {
    uStrobeRunning = false;
    uStrobeHoldToRun = false;
    uStrobePulls = 0;
    uStrobeWaitLong = false;
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static void ultraStrobeObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t ms) {
  if (bus != P4_BODY || id != 0x249u || dlc != 4u || !data) return;
  const uint8_t ctr = data[1] & 0x0Fu;
  if (data[0] != leftStalkChecksumPure(data, ctr)) return;

  portENTER_CRITICAL(&ultraStrobeMux);
  // Ignore our own injected 0x249 echo frames
  const bool isOwnEcho = (uStrobeLastTxMs != 0 && (uint32_t)(ms - uStrobeLastTxMs) <= 60u &&
                          memcmp(data, uStrobeLastTx, 4) == 0);
  if (isOwnEcho) {
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }

  memcpy(uStrobeTpl, data, 4);
  uStrobeTplValid = true;
  uStrobeTplMs = ms;
  // Always keep rolling counter synced to the real SCCM 0x249 stream so VCFRONT
  // never rejects our strobe frames for stale/out-of-sequence counters!
  uStrobeCounter = ctr;

  const uint8_t dir = (data[1] >> 4) & 0x03u; // 1 = PULL (flash), 2 = PUSH (highbeam)
  const bool pulled = (dir == 1u);
  const bool rising = pulled && !uStrobeHumanPull;
  const bool falling = !pulled && uStrobeHumanPull;
  uStrobeHumanPull = pulled;

  if (rising && (uint32_t)(ms - uStrobePrevPullMs) >= 35u) {
    uStrobePrevPullMs = ms;
    uStrobePullDownMs = ms;
    uStrobePullEdges++;

    if (uStrobeRunning && !uStrobeHoldToRun) {
      // Latched mode: any fresh pull cancels immediately after 500 ms guard
      if (uStrobeGestureAtMs == 0 || (uint32_t)(ms - uStrobeGestureAtMs) >= 500u) {
        uStrobeRunning = false;
        uStrobePulls = 0;
        uStrobeWaitLong = false;
      }
    } else if (uStrobeAuth && uStrobeMode == 1u) {
      // Mode 1: Triple-pull within 3 s
      if (uStrobePulls == 0 || (uint32_t)(ms - uStrobeWindowMs) > 3000u) {
        uStrobeWindowMs = ms;
        uStrobePulls = 1;
      } else {
        uStrobePulls++;
      }
      if (uStrobePulls >= 3u) {
        uStrobeRunning = true;
        uStrobeHoldToRun = false;
        uStrobePullHigh = true;
        uStrobeStartMs = ms ? ms : 1u;
        uStrobeLevelMs = 0;
        uStrobeGestureAtMs = ms;
        uStrobePulls = 0;
      }
    }
  }

  // Mode 0: Short pull (30..480 ms) followed within 1000 ms by Long pull (>= 300 ms)
  if (uStrobeAuth && uStrobeMode == 0u) {
    if (falling) {
      if (uStrobeRunning && uStrobeHoldToRun) {
        // Release-to-stop: instantly stop strobing when human lets go!
        uStrobeRunning = false;
        uStrobeHoldToRun = false;
        uStrobeWaitLong = false;
      } else if (!uStrobeRunning) {
        const uint32_t dur = (uint32_t)(ms - uStrobePullDownMs);
        if (dur >= 30u && dur <= 480u) {
          uStrobeWaitLong = true;
          uStrobeShortReleaseMs = ms;
        } else {
          uStrobeWaitLong = false;
        }
      }
    } else if (pulled && !uStrobeRunning && uStrobeWaitLong) {
      if ((uint32_t)(uStrobePullDownMs - uStrobeShortReleaseMs) <= 1000u) {
        if ((uint32_t)(ms - uStrobePullDownMs) >= 300u) {
          // Trigger!
          uStrobeRunning = true;
          uStrobeHoldToRun = (uStrobeSec == 0u);
          uStrobePullHigh = true;
          uStrobeStartMs = ms ? ms : 1u;
          uStrobeLevelMs = 0;
          uStrobeGestureAtMs = ms;
          uStrobeWaitLong = false;
        }
      } else {
        uStrobeWaitLong = false;
      }
    }
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static void ultraStrobeTick() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  // Timeout stale short-pull waiting window
  if (uStrobeWaitLong && !uStrobeHumanPull && (uint32_t)(now - uStrobeShortReleaseMs) > 1000u) {
    uStrobeWaitLong = false;
  }
  // If in release-to-stop mode and stock 0x249 vanished (>600 ms), safety stop
  if (uStrobeRunning && uStrobeHoldToRun && uStrobeTplValid &&
      (uint32_t)(now - uStrobeTplMs) > 600u) {
    uStrobeRunning = false;
    uStrobeHoldToRun = false;
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }
  if (!uStrobeRunning) { portEXIT_CRITICAL(&ultraStrobeMux); return; }
  const uint32_t maxMs = uStrobeSec == 0 ? 30000u : (uint32_t)uStrobeSec * 1000u;
  if ((uint32_t)(now - uStrobeStartMs) >= maxMs) {
    uStrobeRunning = false;
    uStrobeHoldToRun = false;
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }
  // Toggle high/low level every 70 ms (~7 Hz square wave).
  // Re-assert the active level every 20 ms so even while the driver physically
  // holds the stalk pulled back (Mode 0 release-to-stop), our IDLE (0x00) frames
  // cleanly override stock PULL during the 70 ms OFF half-cycle!
  if (uStrobeLevelMs == 0 || (uint32_t)(now - uStrobeLevelMs) >= 70u) {
    if (uStrobeLevelMs != 0) uStrobePullHigh = !uStrobePullHigh;
    uStrobeLevelMs = now ? now : 1u;
    uStrobeTxBeatMs = 0;
  }
  if (uStrobeTxBeatMs != 0 && (uint32_t)(now - uStrobeTxBeatMs) < 20u) {
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }
  const bool pull = uStrobePullHigh;
  uStrobeTxBeatMs = now ? now : 1u;
  uStrobeCounter = (uint8_t)((uStrobeCounter + 1u) & 0x0Fu);
  uint8_t frame[4] = {0, 0, 0, 0};
  if (uStrobeTplValid && (uint32_t)(now - uStrobeTplMs) <= 1500u) {
    memcpy(frame, uStrobeTpl, 4);
  }
  frame[1] = (uint8_t)((frame[1] & 0xC0u) | (pull ? 0x10u : 0x00u) | uStrobeCounter);
  frame[0] = leftStalkChecksumPure(frame, uStrobeCounter);
  memcpy(uStrobeLastTx, frame, 4);
  uStrobeLastTxMs = now ? now : 1u;
  portEXIT_CRITICAL(&ultraStrobeMux);

  if (!canTxBarrierMutex || xSemaphoreTake(canTxBarrierMutex, 0) != pdTRUE) return;
  const uint32_t epoch = canTxEpochSnapshot();
  if (!canTxAdministrativeHold && !canUsbPassive() && p4CanAllRunning() &&
      epoch != 0u && epoch == canTxBarrierState.epoch &&
      (P4_BODY != p4CanBusB() || twaiNonSummonAdmissionOpen())) {
    CanFrame out = {};
    out.bus = P4_BODY;
    out.can_id = 0x249u;
    out.can_dlc = 4u;
    memcpy(out.data, frame, 4);
    const esp_err_t err = p4CanSendFrame(&out);
    if (err == ESP_OK) uStrobeTxOk++; else uStrobeTxFail++;
  }
  xSemaphoreGive(canTxBarrierMutex);
}

static String ultraStrobeStatsJson() {
  portENTER_CRITICAL(&ultraStrobeMux);
  const bool auth = uStrobeAuth, run = uStrobeRunning, holdRun = uStrobeHoldToRun;
  const uint8_t mode = uStrobeMode, sec = uStrobeSec;
  const bool tpl = uStrobeTplValid, waitL = uStrobeWaitLong;
  portEXIT_CRITICAL(&ultraStrobeMux);
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("auth", auth);
  jw.u32("mode", mode);
  jw.u32("sec", sec);
  jw.boolean("running", run);
  jw.boolean("holdToRun", holdRun);
  jw.boolean("waitLong", waitL);
  jw.boolean("tplValid", tpl);
  jw.u32("pullEdges", uStrobePullEdges);
  jw.u32("txOk", uStrobeTxOk);
  jw.u32("txFail", uStrobeTxFail);
  jw.finish();
  return json;
}
