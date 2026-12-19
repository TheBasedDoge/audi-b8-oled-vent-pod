// Safety checks shared by the firmware and the desktop tests (tools/guards_test.cpp): when a
// re-zero, a firmware update or a scan may go ahead, and the sender trim's limits.
#pragma once
#include <math.h>
#include <stdio.h>

namespace guard {

// A fresh RPM reading above this says the engine is running: no manual re-zero then (a steady
// light load near 0 psi could otherwise pass the voltage window and be saved as the atmosphere).
// With no fresh RPM (no adapter, or the car not answering) the voltage and steadiness checks
// in captureZero() are all there is, as before.
static const float ZERO_MAX_RPM = 300;
inline bool engineRunning(bool rpmFresh, float rpm) { return rpmFresh && rpm > ZERO_MAX_RPM; }

// Firmware updates and scans: only with the car parked.
//   OK       a fresh speed of 3 km/h or less, or no adapter connected (bench, ignition off)
//   MOVING   a fresh speed above 3 km/h
//   UNKNOWN  the adapter is connected but there's no fresh speed (it comes with every RPM
//            reading, so this is a dropout or a stalled adapter: wait for it rather than guess)
enum Parked { PARKED_OK, PARKED_MOVING, PARKED_UNKNOWN };
inline Parked parked(bool speedFresh, float kmh, bool obdConnected) {
  if (speedFresh) return kmh > 3 ? PARKED_MOVING : PARKED_OK;
  return obdConnected ? PARKED_UNKNOWN : PARKED_OK;
}
inline const char *parkedError(Parked p, const char *what) {
  static char m[140];
  if (p == PARKED_MOVING) snprintf(m, sizeof(m), "The car is moving. %s when it's parked.", what);
  else if (p == PARKED_UNKNOWN) snprintf(m, sizeof(m), "No speed reading from the car just now, so it can't tell whether it's parked. Try again in a few seconds.");
  else return nullptr;
  return m;
}

// The sender trim learned against the ECU: kept within +-TRIM_MAX_PSI while learning, and the
// same range (ends included) accepted when it's read back at start-up.
static const float TRIM_MAX_PSI = 1.5f;
inline float clampTrim(float t) { return fminf(TRIM_MAX_PSI, fmaxf(-TRIM_MAX_PSI, t)); }
inline bool trimValid(float t) { return t >= -TRIM_MAX_PSI && t <= TRIM_MAX_PSI; }   // NaN fails too

}  // namespace guard
