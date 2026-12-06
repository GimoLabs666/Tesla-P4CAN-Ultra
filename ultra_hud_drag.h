#pragma once
// ─────────────────────────────────────────────────────────────
// Tesla-P4CAN-Ultra — Cyber HUD Telemetry & 0-100 Drag Timer (Features 1 & 2)
//   - 50 Hz high-precision speed decoding from 0x257 (0.08 km/h per bit)
//   - Hardware microsecond timer (esp_timer_get_time) for Dragy-grade splits:
//       * 0 - 60 km/h
//       * 0 - 100 km/h
//       * 60 - 120 km/h (supports both standing launch and rolling overtake!)
//       * Peak power (kW & HP) during run
//       * 64-point Speed-vs-Time curve for live SVG plotting
//       * NVS-persisted Personal Best (PB) records
//   - Unified /api/ultra/hud fast JSON payload for 5 Hz Fullscreen Cyber HUD
// ─────────────────────────────────────────────────────────────

#include <Arduino.h>

#define ULTRA_DRAG_NS        "ultra"
#define ULTRA_DRAG_PB060     "pb060"
#define ULTRA_DRAG_PB0100    "pb0100"
#define ULTRA_DRAG_PB60120   "pb60120"
#define ULTRA_DRAG_PBKW      "pbKwX10"
#define ULTRA_DRAG_PTS       64u

enum UltraDragState : uint8_t {
  UDRAG_IDLE = 0,
  UDRAG_READY = 1,
  UDRAG_RUNNING = 2,
  UDRAG_DONE = 3
};

struct UltraDragPt {
  uint16_t ms;
  uint16_t kphX10;
};

static portMUX_TYPE ultraDragMux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint16_t uHudSpeedKphX10 = 0; // 0.1 km/h precision
static volatile uint32_t uHudSpeedMs = 0;

static volatile bool     uDragArmed = true;
static volatile uint8_t  uDragState = UDRAG_IDLE;
static volatile int64_t  uDragStartUs = 0;
static volatile int64_t  uDrag60Us = 0;       // timestamp when crossing 60 km/h
static volatile uint32_t uDragT060Ms = 0;
static volatile uint32_t uDragT0100Ms = 0;
static volatile uint32_t uDragT60120Ms = 0;
static volatile uint16_t uDragPeakKwX10 = 0;
static volatile uint16_t uDragMaxKphX10 = 0;

// Rolling 60-120 tracker (works even without standing launch)
static volatile bool     uRollArmed = false;
static volatile int64_t  uRollStartUs = 0;

// Personal bests (NVS persisted; 0 = none)
static volatile uint32_t uPb060Ms = 0;
static volatile uint32_t uPb0100Ms = 0;
static volatile uint32_t uPb60120Ms = 0;
static volatile uint16_t uPbPeakKwX10 = 0;
static volatile bool     uPbDirty = false;

static UltraDragPt       uDragCurve[ULTRA_DRAG_PTS];
static volatile uint8_t  uDragCurveCount = 0;
static volatile uint32_t uDragLastPtMs = 0;

static void ultraDragLoad() {
  Preferences p;
  if (!p.begin(ULTRA_DRAG_NS, true)) return;
  uPb060Ms = p.getUInt(ULTRA_DRAG_PB060, 0);
  uPb0100Ms = p.getUInt(ULTRA_DRAG_PB0100, 0);
  uPb60120Ms = p.getUInt(ULTRA_DRAG_PB60120, 0);
  uPbPeakKwX10 = p.getUShort(ULTRA_DRAG_PBKW, 0);
  p.end();
}

static void ultraDragSavePbIfDirty() {
  if (!uPbDirty) return;
  portENTER_CRITICAL(&ultraDragMux);
  const uint32_t p60 = uPb060Ms, p100 = uPb0100Ms, p60120 = uPb60120Ms;
  const uint16_t pkw = uPbPeakKwX10;
  uPbDirty = false;
  portEXIT_CRITICAL(&ultraDragMux);
  Preferences p;
  if (!p.begin(ULTRA_DRAG_NS, false)) return;
  p.putUInt(ULTRA_DRAG_PB060, p60);
  p.putUInt(ULTRA_DRAG_PB0100, p100);
  p.putUInt(ULTRA_DRAG_PB60120, p60120);
  p.putUShort(ULTRA_DRAG_PBKW, pkw);
  p.end();
}

static void ultraDragControl(const String &action) {
  if (action == "arm" || action == "reset") {
    portENTER_CRITICAL(&ultraDragMux);
    uDragArmed = true;
    uDragState = (uHudSpeedKphX10 < 10u) ? UDRAG_READY : UDRAG_IDLE;
    uDragT060Ms = 0;
    uDragT0100Ms = 0;
    uDragT60120Ms = 0;
    uDragPeakKwX10 = 0;
    uDragMaxKphX10 = 0;
    uDragCurveCount = 0;
    uDragStartUs = 0;
    uDrag60Us = 0;
    uRollArmed = false;
    portEXIT_CRITICAL(&ultraDragMux);
  } else if (action == "clearPb") {
    portENTER_CRITICAL(&ultraDragMux);
    uPb060Ms = 0; uPb0100Ms = 0; uPb60120Ms = 0; uPbPeakKwX10 = 0;
    uPbDirty = true;
    portEXIT_CRITICAL(&ultraDragMux);
    ultraDragSavePbIfDirty();
  }
}

static void ultraHudDragObserve(uint32_t id, uint8_t dlc, const uint8_t *data, uint32_t ms) {
  if (!data || id != 0x257u || dlc < 4u) return;
  const uint16_t raw = (uint16_t)((data[1] >> 4) | ((uint16_t)data[2] << 4));
  // 0.08 km/h per bit -> * 8 / 10 = 0.1 km/h units
  const uint16_t kphX10 = (uint16_t)((uint32_t)raw * 8u / 10u);
  if (kphX10 > 3500u) return;

  const int64_t nowUs = esp_timer_get_time();

  // Read live battery discharge power (kW * 10) for peak tracking
  portENTER_CRITICAL(&ultraBattMux);
  const double kw = (uBatt132Seen) ? fabs(((double)uBattVoltMv / 1000.0) * ((double)uBattCurrMa / 1000.0) / 1000.0) : 0.0;
  portEXIT_CRITICAL(&ultraBattMux);
  const uint16_t kwX10 = kw > 600.0 ? 6000u : (uint16_t)(kw * 10.0 + 0.5);

  portENTER_CRITICAL(&ultraDragMux);
  uHudSpeedKphX10 = kphX10;
  uHudSpeedMs = ms;

  // Standing launch state machine
  if (uDragArmed) {
    if (uDragState == UDRAG_IDLE || uDragState == UDRAG_DONE) {
      if (kphX10 < 10u) {
        uDragState = UDRAG_READY;
      }
    } else if (uDragState == UDRAG_READY) {
      if (kphX10 >= 15u) { // crossed 1.5 km/h -> launch!
        uDragState = UDRAG_RUNNING;
        uDragStartUs = nowUs;
        uDrag60Us = 0;
        uDragT060Ms = 0;
        uDragT0100Ms = 0;
        uDragT60120Ms = 0;
        uDragPeakKwX10 = kwX10;
        uDragMaxKphX10 = kphX10;
        uDragCurveCount = 1;
        uDragCurve[0] = {0u, kphX10};
        uDragLastPtMs = 0;
      }
    } else if (uDragState == UDRAG_RUNNING) {
      const uint32_t elMs = (uint32_t)((nowUs - uDragStartUs) / 1000LL);
      if (kwX10 > uDragPeakKwX10) uDragPeakKwX10 = kwX10;
      if (kphX10 > uDragMaxKphX10) uDragMaxKphX10 = kphX10;

      // Record curve point every 200 ms (up to 64 pts = 12.8 s)
      if (uDragCurveCount < ULTRA_DRAG_PTS && (elMs - uDragLastPtMs) >= 200u) {
        uDragCurve[uDragCurveCount++] = {(uint16_t)(elMs > 65000u ? 65000u : elMs), kphX10};
        uDragLastPtMs = elMs;
      }

      if (uDragT060Ms == 0 && kphX10 >= 600u) {
        uDragT060Ms = elMs;
        uDrag60Us = nowUs;
        if (elMs > 800u && (uPb060Ms == 0 || elMs < uPb060Ms)) { uPb060Ms = elMs; uPbDirty = true; }
      }
      if (uDragT0100Ms == 0 && kphX10 >= 1000u) {
        uDragT0100Ms = elMs;
        if (elMs > 1800u && (uPb0100Ms == 0 || elMs < uPb0100Ms)) { uPb0100Ms = elMs; uPbDirty = true; }
        if (uDragPeakKwX10 > uPbPeakKwX10) { uPbPeakKwX10 = uDragPeakKwX10; uPbDirty = true; }
      }
      if (uDrag60Us != 0 && uDragT60120Ms == 0 && kphX10 >= 1200u) {
        const uint32_t s60120 = (uint32_t)((nowUs - uDrag60Us) / 1000LL);
        uDragT60120Ms = s60120;
        if (s60120 > 1200u && (uPb60120Ms == 0 || s60120 < uPb60120Ms)) { uPb60120Ms = s60120; uPbDirty = true; }
        uDragState = UDRAG_DONE;
      }
      // Abort/finish if run timed out (>20 s) or decelerated below 5 km/h after >2 s
      if (elMs > 20000u || (elMs > 2000u && kphX10 < 50u) || (uDragT0100Ms != 0 && elMs > uDragT0100Ms + 4500u)) {
        if (uDragPeakKwX10 > uPbPeakKwX10 && uDragT060Ms != 0) { uPbPeakKwX10 = uDragPeakKwX10; uPbDirty = true; }
        uDragState = UDRAG_DONE;
      }
    }
  }

  // Independent rolling 60-120 km/h overtake timer
  if (uDragState != UDRAG_RUNNING) {
    if (kphX10 >= 500u && kphX10 < 600u) {
      uRollArmed = true;
      uRollStartUs = 0;
    } else if (uRollArmed && uRollStartUs == 0 && kphX10 >= 600u) {
      uRollStartUs = nowUs;
    } else if (uRollArmed && uRollStartUs != 0) {
      const uint32_t rMs = (uint32_t)((nowUs - uRollStartUs) / 1000LL);
      if (kphX10 >= 1200u) {
        uDragT60120Ms = rMs;
        if (rMs > 1200u && (uPb60120Ms == 0 || rMs < uPb60120Ms)) { uPb60120Ms = rMs; uPbDirty = true; }
        uRollArmed = false; uRollStartUs = 0;
      } else if (rMs > 15000u || kphX10 < 550u) {
        uRollArmed = false; uRollStartUs = 0;
      }
    }
  }
  portEXIT_CRITICAL(&ultraDragMux);
}

static String ultraDragStatsJson() {
  ultraDragSavePbIfDirty();
  UltraDragPt pts[ULTRA_DRAG_PTS];
  uint8_t nPts = 0, st = 0;
  uint16_t kph10 = 0, peakKw10 = 0, maxKph10 = 0, pbKw10 = 0;
  uint32_t t60 = 0, t100 = 0, t60120 = 0, pb60 = 0, pb100 = 0, pb60120 = 0;
  portENTER_CRITICAL(&ultraDragMux);
  st = uDragState;
  kph10 = uHudSpeedKphX10;
  peakKw10 = uDragPeakKwX10;
  maxKph10 = uDragMaxKphX10;
  t60 = uDragT060Ms; t100 = uDragT0100Ms; t60120 = uDragT60120Ms;
  pb60 = uPb060Ms; pb100 = uPb0100Ms; pb60120 = uPb60120Ms; pbKw10 = uPbPeakKwX10;
  nPts = uDragCurveCount;
  if (nPts > ULTRA_DRAG_PTS) nPts = ULTRA_DRAG_PTS;
  memcpy(pts, uDragCurve, nPts * sizeof(UltraDragPt));
  portEXIT_CRITICAL(&ultraDragMux);

  const char *stName = st == UDRAG_READY ? "ready" : st == UDRAG_RUNNING ? "running" : st == UDRAG_DONE ? "done" : "idle";
  String out;
  out.reserve(320 + nPts * 14);
  out += "{\"ok\":true,\"state\":\""; out += stName;
  out += "\",\"speedKphX10\":"; out += String(kph10);
  out += ",\"t060Ms\":"; out += String((unsigned long)t60);
  out += ",\"t0100Ms\":"; out += String((unsigned long)t100);
  out += ",\"t60120Ms\":"; out += String((unsigned long)t60120);
  out += ",\"peakKwX10\":"; out += String(peakKw10);
  out += ",\"maxKphX10\":"; out += String(maxKph10);
  out += ",\"pb060Ms\":"; out += String((unsigned long)pb60);
  out += ",\"pb0100Ms\":"; out += String((unsigned long)pb100);
  out += ",\"pb60120Ms\":"; out += String((unsigned long)pb60120);
  out += ",\"pbPeakKwX10\":"; out += String(pbKw10);
  out += ",\"curve\":[";
  for (uint8_t i = 0; i < nPts; ++i) {
    if (i) out += ',';
    out += '['; out += String(pts[i].ms); out += ','; out += String(pts[i].kphX10); out += ']';
  }
  out += "]}";
  return out;
}

// Unified ultra-fast 5 Hz payload for Fullscreen Cyber HUD
static String ultraHudStatsJson() {
  portENTER_CRITICAL(&ultraDragMux);
  const uint16_t kph10 = uHudSpeedKphX10;
  portEXIT_CRITICAL(&ultraDragMux);

  portENTER_CRITICAL(&ultraDrvMux);
  const uint8_t gear = uKdGear;
  const uint8_t pedal = uKdPedalPct;
  const bool kdAct = uKdActive;
  portEXIT_CRITICAL(&ultraDrvMux);

  portENTER_CRITICAL(&stateMux);
  const bool apAct = gateAPActive;
  const uint8_t dasSt = dasAutopilotState4;
  const bool dasValid = dasAutopilotStateValid;
  portEXIT_CRITICAL(&stateMux);

  portENTER_CRITICAL(&blinkAMux);
  const uint8_t turn = activeTurn;
  portEXIT_CRITICAL(&blinkAMux);

  portENTER_CRITICAL(&ultraBattMux);
  const double v = uBatt132Seen ? (uBattVoltMv / 1000.0) : 0.0;
  const double a = uBatt132Seen ? (uBattCurrMa / 1000.0) : 0.0;
  const double pwr = (v * a) / 1000.0;
  const double soc = (uBatt352Seen && uBattFullKwhX10 > 0) ? (100.0 * uBattRemKwhX10 / uBattFullKwhX10) : 0.0;
  const double tMax = uBattTempSeen ? (uBattMaxTempX10 / 10.0) : 0.0;
  const bool battOk = uBatt352Seen;
  const bool tempOk = uBattTempSeen;
  portEXIT_CRITICAL(&ultraBattMux);

  // turnDir: 0=off, 1=left(STALK_DOWN_1), 2=right(STALK_UP_1)
  const uint8_t turnDir = (turn == STALK_DOWN_1) ? 1u : (turn == STALK_UP_1) ? 2u : 0u;

  char buf[24];
  String json;
  JsonWriterArduino jw(json);
  jw.boolean("ok", true);
  jw.u32("speedKphX10", kph10);
  jw.u32("gear", gear);
  jw.u32("pedalPct", pedal);
  jw.boolean("kdActive", kdAct);
  jw.boolean("apActive", apAct);
  jw.u32("dasState", dasValid ? dasSt : 0u);
  jw.u32("turn", turnDir);
  snprintf(buf, sizeof(buf), "%.1f", pwr); jw.string("powerKw", buf);
  jw.boolean("socOk", battOk);
  snprintf(buf, sizeof(buf), "%.0f", soc); jw.string("socPct", buf);
  jw.boolean("tempOk", tempOk);
  snprintf(buf, sizeof(buf), "%.1f", tMax); jw.string("maxTempC", buf);
  jw.finish();
  return json;
}
