// Desktop test for firmware/S5GaugePod_Test/warmup.h: the Warm-up page's drive-so-far numbers
// (replayed from drive 151's oil temperatures) and the move to the page on a cold start and back.
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/warmup_test.cpp -o warmup_test && ./warmup_test
#include <stdio.h>
#include <math.h>
#include "warmup.h"
using namespace wu;
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-70s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }

// drive 151 (41 degF outside): minute, oil, coolant, clutch oil, gearbox oil, diff, km/h
struct P { float m, oil, clt, clu, gbx, dif, kmh; };
static const P D151[] = {
  {0, 36, 36, 45, 45, 41, 0}, {3, 63, 84, 46, 50, 41, 0}, {6.2f, 84, 117, 61, 55, 41, 0}, {9, 97, 129, 63, 59, 41, 0},
  {11, 109, 147, 81, 63, 41, 45}, {13, 136, 189, 97, 75, 46, 69}, {14, 147, 190, 104, 81, 48, 66}, {16.8f, 170, 196, 120, 95, 55, 60},
  {26.3f, 205, 201, 150, 125, 85, 100}, {31.5f, 210, 203, 160, 135, 100, 100}, {35.4f, 212, 204, 165, 140, 104, 100}, {40, 213, 204, 166, 142, 106, 100},
};
static float lerpP(float m, int k) {
  int n = sizeof(D151) / sizeof(D151[0]), i = 0;
  while (i < n - 2 && D151[i + 1].m <= m) i++;
  const P &a = D151[i], &b = D151[i + 1];
  float f = (m - a.m) / (b.m - a.m); if (f < 0) f = 0; if (f > 1) f = 1;
  const float *pa = &a.oil, *pb = &b.oil;
  return pa[k] + (pb[k] - pa[k]) * f;
}

int main() {
  const float mark[5] = {170, 185, 150, 140, 100};

  printf("1. drive 151 replayed at 20 Hz (41 degF, 6 minutes idling first)\n");
  {
    Tracker tr;
    float etaAt14 = NONE, etaAt2 = NONE, etaAt9 = NONE; float secsAt14 = NONE, miAt14 = NONE;
    for (uint32_t ms = 0; ms <= 40 * 60000; ms += 50) {
      float m = ms / 60000.0f, t[5];
      for (int k = 0; k < 5; k++) t[k] = lerpP(m, k);
      tr.step(ms + 5000, true, t, lerpP(m, 5), mark);              // the pod came on 5 s before
      if (ms == 2 * 60000) etaAt2 = tr.etaMin(t[0], mark[0]);
      if (ms == 9 * 60000) etaAt9 = tr.etaMin(t[0], mark[0]);
      if (ms == 14 * 60000) { etaAt14 = tr.etaMin(t[0], mark[0]); secsAt14 = tr.secs(ms + 5000); miAt14 = tr.mi(); }
    }
    printf("     estimate at 2 min %.0f, at 9 min (idling) %.0f, at 14 min %.0f (oil really warm at 16.8)\n", etaAt2, etaAt9, etaAt14);
    printf("     at 14 min: clock %.0f s, %.2f mi; all warm at %.1f min, %.1f mi\n", secsAt14, miAt14, tr.doneSecs / 60, tr.doneMi);
    expect(fabsf(secsAt14 - 840) < 1, "clock counts from the engine starting");
    expect(etaAt2 > 3 && etaAt2 < 40, "an estimate from 1.5 minutes in");
    expect(etaAt14 >= 2 && etaAt14 <= 5, "14 minutes in: oil warm in 2-5 minutes (it took 2.8)");
    expect(has(tr.doneSecs) && fabsf(tr.doneSecs / 60 - 35.4f) < 0.2f, "all warm when the gearbox oil got there (35.4 min)");
    expect(tr.etaMin(171, 170) == NONE, "no estimate once the oil is warm");
  }

  printf("2. no estimate while the oil isn't rising\n");
  {
    Tracker tr; float t[5] = {120, 150, 90, 80, 60};
    for (uint32_t ms = 0; ms < 5 * 60000; ms += 50) tr.step(ms, true, t, 0, mark);
    expect(tr.etaMin(120, 170) == NONE, "steady oil: none");
  }

  printf("3. miles, and a stall doesn't restart the clock\n");
  {
    Tracker tr; float t[5] = {100, 120, 80, 70, 60};
    for (uint32_t ms = 0; ms < 60000; ms += 50) tr.step(ms, true, t, 96.56f, mark);   // 60 mph for a minute
    for (uint32_t ms = 60000; ms < 70000; ms += 50) tr.step(ms, false, t, 0, mark);    // stalled
    for (uint32_t ms = 70000; ms < 80000; ms += 50) tr.step(ms, true, t, 0, mark);
    expect(fabsf(tr.mi() - 1.0f) < 0.02f, "a minute at 60 mph is a mile");
    expect(fabsf(tr.secs(80000) - 80) < 0.1f, "the clock carries on through a stall");
  }

  printf("4. all warm ignores a reading that never comes (no diff), needs oil and coolant\n");
  {
    Tracker tr; float t[5] = {175, 190, 155, 145, NONE};
    tr.step(0, true, t, 0, mark); tr.step(100, true, t, 0, mark);
    expect(has(tr.doneSecs), "all warm without a diff reading");
    Tracker t2; float u[5] = {175, NONE, 155, 145, 120};
    t2.step(0, true, u, 0, mark);
    expect(!has(t2.doneSecs), "not without the coolant");
  }

  printf("5. the page: cold start, warm start, you moving, switched off\n");
  {
    AutoPage a;
    expect(a.step(true, NONE, 170, false, false, false) == NONE_ACT, "nothing before the first oil reading");
    expect(a.step(true, 60, 170, false, false, false) == GO_WARM, "cold oil at the first reading: to Warm-up");
    expect(a.step(true, 120, 170, true, true, false) == NONE_ACT, "stays while warming");
    expect(a.step(true, 171, 170, false, true, false) == NONE_ACT, "warm while a warning has the screen: waits");
    expect(a.step(true, 172, 170, true, true, false) == GO_BACK, "back on Warm-up and warm: back to your page");
    expect(a.step(true, 100, 170, false, false, false) == NONE_ACT, "only once a drive");
    AutoPage b;
    expect(b.step(true, 190, 170, false, false, false) == NONE_ACT, "warm start: stays on your page");
    expect(b.step(true, 120, 170, false, false, false) == NONE_ACT, "and oil cooling later doesn't bring it back");
    AutoPage c;
    c.step(true, 60, 170, false, false, false);
    expect(c.step(true, 80, 170, true, false, true) == NONE_ACT, "you change page: no way back");
    expect(c.step(true, 175, 170, true, false, true) == NONE_ACT, "even once warm");
    AutoPage d;
    expect(d.step(false, 60, 170, false, false, false) == NONE_ACT, "switched off: never moves");
    AutoPage e;
    expect(e.step(true, 60, 170, true, false, false) == NONE_ACT, "already on Warm-up (your page): nothing to do");
    expect(e.step(true, 175, 170, true, false, false) == NONE_ACT, "and it stays there once warm");
    AutoPage g;
    expect(g.step(true, NONE, 170, false, false, false) == NONE_ACT, "adapter still connecting: waits (no time limit)");
    expect(g.step(true, NONE, 170, false, false, false) == NONE_ACT, "still waiting");
    expect(g.step(true, 55, 170, false, false, false) == GO_WARM, "first oil reading, however late: to Warm-up");
    AutoPage h;
    h.step(true, NONE, 170, false, false, false);
    expect(h.step(true, NONE, 170, false, false, true) == NONE_ACT, "you change page while it waits");
    expect(h.step(true, 55, 170, false, false, true) == NONE_ACT, "then cold oil arrives: stays where you put it");
    AutoPage f;
    f.step(true, 60, 170, false, false, false);
    expect(f.step(false, 90, 170, true, true, false) == GO_BACK, "switched off while showing it: back to your page");
  }

  printf(fails ? "%d FAILED\n" : "all warm-up tests passed\n", fails);
  return fails != 0;
}
