// Desktop test for firmware/S5GaugePod_Test/guards.h: when a re-zero, a firmware update or a
// scan may go ahead, and the sender trim's limits (1.1.3 review fixes).
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/guards_test.cpp -o guards_test && ./guards_test
#include <stdio.h>
#include <string.h>
#include "guards.h"
using namespace guard;
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-66s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }

int main() {
  printf("1. re-zero\n");
  expect(engineRunning(true, 750), "idle (750 rpm, fresh): refused");
  expect(engineRunning(true, 2500), "cruising near 0 psi (2500 rpm): refused");
  expect(!engineRunning(true, 0), "ignition on, engine off (0 rpm): allowed");
  expect(!engineRunning(true, 200), "cranking speed: allowed (the steadiness check rejects it)");
  expect(!engineRunning(false, 2500), "no fresh RPM (no adapter): allowed, voltage checks only");

  printf("2. firmware update / scan: parked?\n");
  expect(parked(true, 0, true) == PARKED_OK, "connected, 0 km/h: ok");
  expect(parked(true, 3, true) == PARKED_OK, "connected, 3 km/h (creep / noise): ok");
  expect(parked(true, 40, true) == PARKED_MOVING, "connected, 40 km/h: moving");
  expect(parked(false, 40, true) == PARKED_UNKNOWN, "connected but the speed went stale: refused (was allowed)");
  expect(parked(false, 0, false) == PARKED_OK, "no adapter (bench, ignition off): ok");
  expect(parked(true, 40, false) == PARKED_MOVING, "a fresh speed counts even mid-reconnect");
  expect(parkedError(PARKED_OK, "Update") == nullptr, "no message when parked");
  const char *m = parkedError(PARKED_MOVING, "Update");
  expect(m && strstr(m, "moving") && strstr(m, "Update when"), "moving: says so");
  m = parkedError(PARKED_UNKNOWN, "Scan");
  expect(m && strstr(m, "No speed reading"), "unknown: says there's no speed reading");

  printf("3. sender trim limits\n");
  expect(clampTrim(2.0f) == TRIM_MAX_PSI && clampTrim(-9.0f) == -TRIM_MAX_PSI, "learning clamps to +-1.5 psi");
  expect(trimValid(clampTrim(5.0f)) && trimValid(clampTrim(-5.0f)), "a trim at the limit survives a restart (was reset to 0)");
  expect(trimValid(0.42f) && trimValid(-1.49f), "values inside are kept");
  expect(!trimValid(1.51f) && !trimValid(-1.6f), "values outside are reset");
  expect(!trimValid(NAN), "garbage (NaN) is reset");

  printf("4. a new firmware's first runs\n");
  auto runs = [](const char *how) { int sc = 0, n = 0; for (const char *c = how; *c; c++, n++) { sc = trialStart(sc, *c == 'c'); if (sc < 0) return n; } return -1; };   // c = after a crash, p = after a power cut
  expect(runs("pppp") == -1, "power dips while cranking, three in a row: kept (1.3.6 went back after one)");
  expect(runs("pcccccc") == 3, "3 crashes: goes back at the next start");
  expect(runs("pppppppppp") == 6, "6 starts that never reach 30 s (a hang): goes back");
  expect(runs("pcpc") == -1 && runs("cp") == -1, "two crashes among others: not yet; a crash before the update doesn't count");
  expect(fetched(0, 10400, 0) == FETCH_NONE && fetched(10401, 10401, 0) == FETCH_DONE, "a fetched update that's now running");
  expect(fetched(10401, 10400, 0) == FETCH_AGAIN && fetched(10401, 10400, 1) == FETCH_BAD, "one that isn't: once more, then not again");

  printf("5. home Wi-Fi\n");
  auto H = [](bool fresh, float kmh, bool obd) { Home h = {}; h.ready = h.work = true; h.speedFresh = fresh; h.kmh = kmh; h.obd = obd; h.freeKB = 55; return h; };
  Home h = H(true, 0, true);
  expect(homeLook(h) && homeLook(H(true, 20, true)), "parked or creeping up the drive: looks");
  expect(!homeLook(H(true, 50, true)) && !homeLook(H(false, 0, true)), "driving, or no speed just now: doesn't");
  expect(homeLook(H(false, 0, false)), "no adapter (bench): looks");
  h.inUse = true; expect(!homeLook(h), "the pod's page is in use: waits");
  h.asked = true; expect(homeLook(h), "...unless it was asked to");
  h.busy = true; expect(!homeLook(h) && homeLeave(h), "an update or a scan: doesn't, and lets go");
  h = H(true, 0, true); h.work = false; expect(!homeLook(h), "nothing to send: doesn't");
  h = H(true, 0, true); h.freeKB = 20; expect(!homeLook(h) && !homeLeave(h), "short of memory: doesn't start, may finish");
  h.freeKB = 10; expect(homeLeave(h), "nearly out: lets go");
  expect(!homeLeave(H(true, 30, true)) && homeLeave(H(true, 45, true)), "driving off: lets go over 40 km/h");
  h = H(true, 0, true); h.ready = false; expect(!homeLook(h) && homeLeave(h), "switched off");

  printf(fails ? "%d FAILED\n" : "all guard tests passed\n", fails);
  return fails != 0;
}
