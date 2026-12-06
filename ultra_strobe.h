#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — High-Beam Strobe & Rear Fog Flash (Feature 4)
//   - High-beam strobe on P4_BODY 0x249 (SCCM_leftStalk), 70 ms square wave
//     (~7 Hz), exact leftStalkChecksumPure CRC8 model.
//   - Gesture trigger: 3x high-beam pull within 3 s starts strobe; 1x pull stops.
//   - Configurable duration: 0 = manual stop, or 2..15 s auto-stop.
//   - Also supports direct Web UI Start/Stop button for closed-course testing.
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "auto_blinker_pure.h"

#define ULTRA_STR_NS         "ultra"
#define ULTRA_STR_KEY_ON     "hbStrOn"
#define ULTRA_STR_KEY_SEC    "hbStrSec"

static portMUX_TYPE ultraStrobeMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     uStrobeAuth = false;   // NVS persisted gesture enable
static volatile uint8_t  uStrobeSec = 5;        // 0 = manual, 2..15 s
static volatile bool     uStrobeRunning = false;
static uint32_t          uStrobeStartMs = 0;
static uint32_t          uStrobeLevelMs = 0;
static bool              uStrobePullHigh = true;
static uint32_t          uStrobeGestureAtMs = 0;

static uint8_t           uStrobeTpl[4] = {0, 0, 0, 0};
static bool              uStrobeTplValid = false;
static uint32_t          uStrobeTplMs = 0;
static uint8_t           uStrobeCounter = 0;

static uint8_t           uStrobePrevDir = 0;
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
  uint8_t sec = p.getUChar(ULTRA_STR_KEY_SEC, 5);
  p.end();
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 5;
  portENTER_CRITICAL(&ultraStrobeMux);
  uStrobeAuth = on;
  uStrobeSec = sec;
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static bool ultraStrobeSave(bool auth, uint8_t sec) {
  if (sec != 0 && (sec < 2 || sec > 15)) sec = 5;
  Preferences p;
  if (!p.begin(ULTRA_STR_NS, false)) return false;
  const bool ok = p.putBool(ULTRA_STR_KEY_ON, auth) == sizeof(bool) &&
                  p.putUChar(ULTRA_STR_KEY_SEC, sec) == 1;
  p.end();
  if (ok) {
    portENTER_CRITICAL(&ultraStrobeMux);
    uStrobeAuth = auth;
    uStrobeSec = sec;
    if (!auth) { uStrobeRunning = false; uStrobePulls = 0; }
    portEXIT_CRITICAL(&ultraStrobeMux);
  }
  return ok;
}

static void ultraStrobeSetRunning(bool run) {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  if (run) {
    uStrobeRunning = true;
    uStrobePullHigh = true;
    uStrobeStartMs = now ? now : 1u;
    uStrobeLevelMs = 0;
    uStrobeGestureAtMs = 0;
    uStrobePulls = 0;
  } else {
    uStrobeRunning = false;
    uStrobePulls = 0;
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static void ultraStrobeObserve(uint8_t bus, uint32_t id, uint8_t dlc,
                               const uint8_t *data, uint32_t ms) {
  if (bus != P4_BODY || id != 0x249u || dlc != 4u || !data) return;
  const uint8_t ctr = data[1] & 0x0Fu;
  if (data[0] != leftStalkChecksumPure(data, ctr)) return;
  const uint8_t dir = (data[1] >> 4) & 0x0Fu;

  portENTER_CRITICAL(&ultraStrobeMux);
  memcpy(uStrobeTpl, data, 4);
  uStrobeTplValid = true;
  uStrobeTplMs = ms;
  if (!uStrobeRunning) uStrobeCounter = ctr;

  const bool pullEdge = (dir == 1u && uStrobePrevDir != 1u &&
                         (uint32_t)(ms - uStrobePrevPullMs) >= 40u);
  uStrobePrevDir = dir;
  if (pullEdge) {
    uStrobePrevPullMs = ms;
    uStrobePullEdges++;
    if (uStrobeRunning) {
      if (uStrobeGestureAtMs == 0 || (uint32_t)(ms - uStrobeGestureAtMs) >= 600u) {
        uStrobeRunning = false;
        uStrobePulls = 0;
      }
    } else if (uStrobeAuth) {
      if (uStrobePulls == 0 || (uint32_t)(ms - uStrobeWindowMs) > 3000u) {
        uStrobeWindowMs = ms;
        uStrobePulls = 1;
      } else {
        uStrobePulls++;
      }
      if (uStrobePulls >= 3u) {
        uStrobeRunning = true;
        uStrobePullHigh = true;
        uStrobeStartMs = ms ? ms : 1u;
        uStrobeLevelMs = 0;
        uStrobeGestureAtMs = ms;
        uStrobePulls = 0;
      }
    }
  }
  portEXIT_CRITICAL(&ultraStrobeMux);
}

static void ultraStrobeTick() {
  const uint32_t now = (uint32_t)millis();
  portENTER_CRITICAL(&ultraStrobeMux);
  if (!uStrobeRunning) { portEXIT_CRITICAL(&ultraStrobeMux); return; }
  const uint32_t maxMs = uStrobeSec == 0 ? 30000u : (uint32_t)uStrobeSec * 1000u;
  if ((uint32_t)(now - uStrobeStartMs) >= maxMs) {
    uStrobeRunning = false;
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }
  if (uStrobeLevelMs != 0 && (uint32_t)(now - uStrobeLevelMs) < 70u) {
    portEXIT_CRITICAL(&ultraStrobeMux);
    return;
  }
  const bool pull = uStrobePullHigh;
  uStrobePullHigh = !uStrobePullHigh;
  uStrobeLevelMs = now ? now : 1u;
  uStrobeCounter = (uint8_t)((uStrobeCounter + 1u) & 0x0Fu);
  uint8_t frame[4] = {0, 0, 0, 0};
  if (uStrobeTplValid && (uint32_t)(now - uStrobeTplMs) <= 1500u) {
    memcpy(frame, uStrobeTpl, 4);
  }
  frame[1] = (uint8_t)((frame[1] & 0xC0u) | (pull ? 0x10u : 0x00u) | uStrobeCounter);
  frame[0] = leftStalkChecksumPure(frame, uStrobeCounter);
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
  const bool auth = uStrobeAuth, run = uStrobeRunning;
  const uint8_t sec = uStrobeSec;
  const bool tpl = uStrobeTplValid;
  portEXIT_CRITICAL(&ultraStrobeMux);
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.boolean("auth", auth);
  jw.u32("sec", sec);
  jw.boolean("running", run);
  jw.boolean("tplValid", tpl);
  jw.u32("pullEdges", uStrobePullEdges);
  jw.u32("txOk", uStrobeTxOk);
  jw.u32("txFail", uStrobeTxFail);
  jw.finish();
  return json;
}
