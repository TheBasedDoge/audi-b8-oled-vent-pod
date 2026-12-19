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

  printf(fails ? "%d FAILED\n" : "all guard tests passed\n", fails);
  return fails != 0;
}
