// Safety checks shared by the firmware and the desktop tests (tools/guards_test.cpp): when a
// re-zero, a firmware update or a scan may go ahead, and the sender trim's limits.
#pragma once
#include <math.h>
#include <stdio.h>
#include <stdint.h>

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

// A new firmware's first run. It's kept once it has run 30 s; until then every start is counted, and the
// pod goes back to the previous build after 3 crashes or 6 starts that never got that far. Before 1.4.0 a
// single short start did it, and the power dipping while the engine cranks is enough for that.
//   score  what the last start left (0 = the first one); returns the score to store, or -1 = go back
static const int TRIAL_LIMIT = 6;
inline int trialStart(int score, bool crashed) {
  if (score > 0 && crashed) score++;
  return score >= TRIAL_LIMIT ? -1 : score + 1;
}
// After an update fetched from the share: want = the version its file name gave, run = what's running now.
enum Fetched { FETCH_NONE, FETCH_DONE, FETCH_AGAIN, FETCH_BAD };
inline Fetched fetched(uint32_t want, uint32_t run, int tries) {
  if (!want) return FETCH_NONE;
  if (want == run) return FETCH_DONE;
  return tries >= 1 ? FETCH_BAD : FETCH_AGAIN;     // it didn't start, or the file isn't what its name says: twice, then never again
}

// Home Wi-Fi (home_link.h): when to look for it, and when to let go
struct Home {
  bool  ready;                                    // switched on and filled in
  bool  speedFresh; float kmh; bool obd;          // as for parked()
  bool  inUse;                                    // the pod's own page was used in the last minute (joining moves the pod's network to another channel)
  bool  busy;                                     // a phone update, a scan or the damper test is running
  bool  asked;                                    // "Try it now"
  bool  work;                                     // there may be something to send or fetch
  uint32_t freeKB;                                // internal RAM
};
static const float HOME_SLOW_KMH = 25, HOME_GONE_KMH = 40;
static const uint32_t HOME_MIN_KB = 34, HOME_LOW_KB = 14;
inline bool homeLook(const Home &h) {
  if (!h.ready || h.busy || h.freeKB < HOME_MIN_KB) return false;
  if (h.speedFresh ? h.kmh > HOME_SLOW_KMH : h.obd) return false;   // connected but no speed: wait for it
  return h.asked || (h.work && !h.inUse);
}
inline bool homeLeave(const Home &h) { return !h.ready || h.busy || h.freeKB < HOME_LOW_KB || (h.speedFresh && h.kmh > HOME_GONE_KMH); }

}  // namespace guard
