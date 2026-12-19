// Warm-up: what the Warm-up page shows (time and miles since the engine started, when the oil will
// be warm, when everything got there) and when the pod moves to that page and back.
// Plain C++ with no Arduino calls, so tools/warmup_test.cpp runs it on a PC.
#pragma once
#include <math.h>
#include <stdint.h>

namespace wu {

static const float NONE = -9999.0f;                   // same as gr::NOV: no value
static inline bool has(float v) { return v > -9000.0f; }

// ---------------------------------------------------------------- the drive so far
// The pod starts with the ignition, so "since the engine started" is since the first time it ran
// after power-on; a stall and restart carries on.
// When the oil will be warm: from how fast it has been warming over the last few minutes (idling
// warms it about half as fast as driving, drive 151: 7 against 13 degF a minute), so the estimate
// follows what you're doing. None for the first 1.5 minutes, or while it isn't rising.
struct Tracker {
  static const int N = 19;                            // oil every 10 s: 3 minutes
  uint32_t startMs = 0, lastMs = 0, sampleMs = 0;
  bool started = false;
  double miles = 0;
  float oilT[N]; uint32_t oilAt[N]; int oilN = 0, oilHead = 0;
  bool reached[5] = {false, false, false, false, false}, seen[5] = {false, false, false, false, false};
  float doneSecs = NONE, doneMi = NONE;

  // t: oil, coolant, clutch oil, gearbox oil, diff (degF, NONE = no reading); kmh: NONE = no reading
  void step(uint32_t now, bool running, const float t[5], float kmh, const float mark[5]) {
    if (!started) { if (!running) return; started = true; startMs = lastMs = sampleMs = now; }
    float dt = (now - lastMs) / 3600000.0f; lastMs = now;
    if (running && has(kmh) && kmh > 0 && dt < 0.01f) miles += kmh * 0.621371f * dt;
    for (int i = 0; i < 5; i++) if (has(t[i])) { seen[i] = true; if (t[i] >= mark[i]) reached[i] = true; }
    // everything with a reading has been warm (once each: a gearbox oil that dips a degree after
    // getting there still counts), oil and coolant at least
    if (!has(doneSecs) && reached[0] && reached[1]) {
      bool all = true;
      for (int i = 2; i < 5; i++) if (seen[i] && !reached[i]) all = false;
      if (all) { doneSecs = secs(now); doneMi = (float)miles; }
    }
    if (has(t[0]) && now - sampleMs >= 10000 - 50) {
      sampleMs = now;
      oilT[oilHead] = t[0]; oilAt[oilHead] = now;
      oilHead = (oilHead + 1) % N; if (oilN < N) oilN++;
    }
  }
  float secs(uint32_t now) const { return started ? (now - startMs) / 1000.0f : NONE; }
  float mi() const { return started ? (float)miles : NONE; }
  // minutes until the oil reaches `mark` (NONE: no estimate)
  float etaMin(float oil, float mark) const {
    if (!has(oil) || oil >= mark || oilN < 10) return NONE;            // 1.5 minutes of samples first
    int newest = (oilHead + N - 1) % N, oldest = (oilHead + N - oilN) % N;
    float span = (oilAt[newest] - oilAt[oldest]) / 60000.0f;
    if (span < 1.4f) return NONE;
    float rate = (oilT[newest] - oilT[oldest]) / span;                 // degF a minute
    if (rate < 0.5f) return NONE;                                      // not warming (or barely)
    float m = (mark - oil) / rate;
    return m > 60 ? NONE : ceilf(m);
  }
};

// ---------------------------------------------------------------- the page
// At power-on, if the first oil reading is below its warm mark, show the Warm-up page; once the oil is
// warm, go back to the page you were on. It waits for that first reading however long the adapter
// takes to connect (the oil is read within a few seconds of it answering); changing page yourself
// while it waits means you've picked what to look at, so it doesn't move. Moving to another page
// yourself while it shows Warm-up cancels the way back (the pod leaves you where you went). Only on the first reading: oil that cools later (a long
// stop) doesn't bring it back. If a warning or the Last Pull page is up when the oil gets warm, the
// way back waits until the pod has returned to the Warm-up page.
enum Act { NONE_ACT = 0, GO_WARM, GO_BACK };
struct AutoPage {
  uint8_t st = 0;                                     // 0 waiting for the first oil reading, 1 on it, 2 finished
  Act step(bool enabled, float oil, float mark, bool onWarmPage, bool autoPaged, bool userMoved) {
    if (st == 0) {
      if (userMoved) { st = 2; return NONE_ACT; }     // you chose a page before the car answered
      if (!has(oil)) return NONE_ACT;
      if (!enabled || oil >= mark || onWarmPage) { st = 2; return NONE_ACT; }
      st = 1; return GO_WARM;
    }
    if (st == 1) {
      if (userMoved) { st = 2; return NONE_ACT; }
      if (has(oil) && oil >= mark && onWarmPage && autoPaged) { st = 2; return GO_BACK; }
      if (!enabled && onWarmPage && autoPaged) { st = 2; return GO_BACK; }   // switched off meanwhile
    }
    return NONE_ACT;
  }
};

}  // namespace wu
