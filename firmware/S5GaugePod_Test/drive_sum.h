// =====================================================================
//  S5 Gauge Pod - drive summaries for the Logs tab
//
//  The pod loses power with the ignition, so it never sees a drive "finish". Instead, at the next
//  start the log task reads each finished log it hasn't summed up yet and keeps one line per drive
//  in an index next to the logs (drives.idx): how long, how far, how many pulls, peak boost, top
//  RPM and which warnings came up.
//
//  Plain C++ over the CSV text, so tools/drive_sum_test.cpp checks it against real logs.
// =====================================================================
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

namespace dsum {

struct Sum {
  uint32_t secs = 0;
  float    miles = 0;
  uint16_t pulls = 0;
  float    peak = -99;          // psi
  uint16_t maxRpm = 0;
  char     warn[48] = "";       // e.g. "KNOCK x2, LEAN"
  uint32_t rows = 0;
};

struct Acc {
  int cMs = -1, cPsi = -1, cRpm = -1, cKmh = -1, cPedal = -1, cWarn = -1;
  bool header = false;
  uint32_t ms0 = 0, msLast = 0;
  bool haveMs = false;
  double km = 0;
  float lastKmh = -1;
  // pull: boost past 5 psi until it falls below 3; counts if it reached 8 psi with the pedal past 80 % and lasted 1.5 s
  bool inBoost = false; uint32_t boostT0 = 0; float boostPeak = 0, boostPedal = 0;
  char lastWarn[32] = "";
  char kinds[4][12] = {"", "", "", ""}; uint16_t kindN[4] = {0, 0, 0, 0};
  Sum s;
};

// split a CSV line in place; returns the number of fields (up to max)
static int split(char *l, char **f, int max) {
  int n = 0;
  f[n++] = l;
  for (char *p = l; *p && n < max; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  for (char *p = f[n - 1]; *p; p++) if (*p == '\r' || *p == '\n') { *p = 0; break; }
  return n;
}

static void headerLine(Acc &a, char *l) {
  char *f[80]; int n = split(l, f, 80);
  for (int i = 0; i < n; i++) {
    if (!strcmp(f[i], "ms")) a.cMs = i;
    else if (!strcmp(f[i], "psi")) a.cPsi = i;
    else if (!strcmp(f[i], "rpm")) a.cRpm = i;
    else if (!strcmp(f[i], "speed_kmh")) a.cKmh = i;
    else if (!strcmp(f[i], "pedal_pct")) a.cPedal = i;
    else if (!strcmp(f[i], "warning")) a.cWarn = i;
  }
  a.header = a.cMs >= 0;
}

static void noteWarn(Acc &a, const char *w) {
  char k[12]; int i = 0;                           // its first word: KNOCK, LEAN, FUEL ...
  while (w[i] && w[i] != ' ' && i < 11) { k[i] = w[i]; i++; }
  k[i] = 0;
  if (!k[0]) return;
  for (int j = 0; j < 4; j++) {
    if (!strcmp(a.kinds[j], k)) { a.kindN[j]++; return; }
    if (!a.kinds[j][0]) { strcpy(a.kinds[j], k); a.kindN[j] = 1; return; }
  }
}

// one line of the log (the first must be the header). l is changed.
static void line(Acc &a, char *l) {
  if (!a.header) { headerLine(a, l); return; }
  char *f[80]; int n = split(l, f, 80);
  if (a.cMs >= n || !f[a.cMs][0]) return;          // a line cut short by a power cut
  char *e; unsigned long ms = strtoul(f[a.cMs], &e, 10);
  if (e == f[a.cMs]) return;
  a.s.rows++;
  if (!a.haveMs) { a.ms0 = (uint32_t)ms; a.haveMs = true; }
  uint32_t dt = (uint32_t)ms - a.msLast;
  auto num = [&](int c, float &out) { if (c < 0 || c >= n || !f[c][0]) return false; out = strtof(f[c], nullptr); return true; };
  float kmh;
  if (num(a.cKmh, kmh)) {
    if (a.lastKmh >= 0 && a.msLast && dt > 0 && dt < 2000) a.km += (a.lastKmh + kmh) * 0.5 * dt / 3600000.0;
    a.lastKmh = kmh;
  }
  a.msLast = (uint32_t)ms;
  float v;
  if (num(a.cRpm, v) && v > a.s.maxRpm && v < 9000) a.s.maxRpm = (uint16_t)v;
  float psi;
  if (num(a.cPsi, psi)) {
    if (psi > a.s.peak && psi < 40) a.s.peak = psi;
    float ped = 0; num(a.cPedal, ped);
    if (!a.inBoost && psi > 5) { a.inBoost = true; a.boostT0 = (uint32_t)ms; a.boostPeak = psi; a.boostPedal = ped; }
    else if (a.inBoost) {
      if (psi > a.boostPeak) a.boostPeak = psi;
      if (ped > a.boostPedal) a.boostPedal = ped;
      if (psi < 3) {
        if (a.boostPeak >= 8 && a.boostPedal >= 80 && (uint32_t)ms - a.boostT0 >= 1500) a.s.pulls++;
        a.inBoost = false;
      }
    }
  }
  if (a.cWarn >= 0 && a.cWarn < n) {
    const char *w = f[a.cWarn];
    if (w[0] && strncmp(w, a.lastWarn, sizeof(a.lastWarn) - 1)) noteWarn(a, w);   // a new warning (or a different one)
    snprintf(a.lastWarn, sizeof(a.lastWarn), "%s", w);
  }
}

static Sum finish(Acc &a) {
  Sum s = a.s;
  if (a.haveMs && a.msLast > a.ms0) s.secs = (a.msLast - a.ms0) / 1000;
  s.miles = (float)(a.km * 0.621371);
  if (s.peak < -90) s.peak = 0;
  s.warn[0] = 0;
  for (int j = 0; j < 4 && a.kinds[j][0]; j++) {
    char b[20];
    if (a.kindN[j] > 1) snprintf(b, sizeof(b), "%s%s x%u", j ? ", " : "", a.kinds[j], a.kindN[j]);
    else snprintf(b, sizeof(b), "%s%s", j ? ", " : "", a.kinds[j]);
    if (strlen(s.warn) + strlen(b) < sizeof(s.warn)) strcat(s.warn, b);
  }
  return s;
}

// one line of the index: name|secs|miles x10|pulls|peak x10|rpm|warnings
static int format(const char *name, const Sum &s, char *out, size_t n) {
  return snprintf(out, n, "%s|%lu|%ld|%u|%ld|%u|%s\n", name, (unsigned long)s.secs, (long)(s.miles * 10 + 0.5f), s.pulls,
                  (long)(s.peak * 10 + (s.peak >= 0 ? 0.5f : -0.5f)), s.maxRpm, s.warn);
}
// parse an index line back; returns false if it isn't one. name gets the file name.
static bool parse(const char *l, char *name, size_t nn, Sum &s) {
  const char *p = strchr(l, '|');
  if (!p || (size_t)(p - l) >= nn) return false;
  memcpy(name, l, p - l); name[p - l] = 0;
  unsigned long secs; long mi10, pk10; unsigned pulls, rpm;
  int got = sscanf(p + 1, "%lu|%ld|%u|%ld|%u|", &secs, &mi10, &pulls, &pk10, &rpm);
  if (got != 5) return false;
  s.secs = secs; s.miles = mi10 / 10.0f; s.pulls = (uint16_t)pulls; s.peak = pk10 / 10.0f; s.maxRpm = (uint16_t)rpm;
  const char *w = p + 1;
  for (int k = 0; k < 5 && w; k++) w = strchr(w, '|') ? strchr(w, '|') + 1 : nullptr;
  s.warn[0] = 0;
  if (w) { snprintf(s.warn, sizeof(s.warn), "%s", w); char *z = strpbrk(s.warn, "\r\n"); if (z) *z = 0; }
  return true;
}

}  // namespace dsum
