// =====================================================================
//  S5 Gauge Pod - maintenance minder
//
//  The B8.5 has no real service reminder, so the pod keeps one: a list of jobs, each due after so
//  many miles or months since it was last done, whichever comes first. Miles come from the car's
//  odometer (engine 22121C, read once a minute; the last one is kept so the list works before OBD
//  connects), dates from the pod's clock.
//
//  Defaults are Audi of America's recurring intervals for the supercharged 3.0T with S tronic,
//  except the engine oil (6,000 mi for a tuned car) and the spark plugs (50,000 mi). Every job can
//  be switched off, renamed and re-timed on the web page's Service tab; your own jobs can be added.
//
//  Plain C++ (no Arduino), so tools/service_test.cpp can check it on a desktop. The sketch keeps
//  it in Preferences (survives firmware updates and a format of the log storage).
// =====================================================================
#pragma once
#include <stdint.h>
#include <string.h>
#include <stdio.h>

namespace svc {

static const int MAX_ITEMS = 16, MAX_HIST = 30;
static const uint32_t MAGIC = 0x53564331;          // "SVC1"

struct Item {
  char     name[24];           // shown on the web page
  char     shortName[16];      // shown on the pod (capitals, short)
  char     note[48];           // e.g. "NGK, gap 0.026"
  uint32_t intMi;              // every so many miles (0 = not by miles)
  uint16_t intMo;              // every so many months (0 = not by time)
  uint8_t  enabled;
  uint8_t  builtin;            // one of the defaults (can be switched off, not deleted)
  uint32_t lastMi;             // odometer when last done (0 = not entered)
  uint32_t lastDay;            // day it was last done, days since 1970-01-01 (0 = not entered)
  uint16_t defMi, defMo;       // the default intervals, for "back to default"
};
struct Hist {                  // one job done
  uint32_t day, mi;
  uint8_t  item;
  char     name[23];           // its name then (the item can be renamed or deleted later)
  char     note[32];
};
struct Book {
  uint32_t magic;
  uint8_t  n, nh, pad[2];
  Item     it[MAX_ITEMS];
  Hist     h[MAX_HIST];        // newest first
};

static void setItem(Item &i, const char *name, const char *shortName, uint32_t mi, uint16_t mo) {
  memset(&i, 0, sizeof(i));
  snprintf(i.name, sizeof(i.name), "%s", name);
  snprintf(i.shortName, sizeof(i.shortName), "%s", shortName);
  i.intMi = mi; i.intMo = mo; i.enabled = 1; i.builtin = 1;
  i.defMi = (uint16_t)(mi / 100); i.defMo = mo;      // miles stored /100 to fit (max 6.5 million)
}

static void defaults(Book &b) {
  memset(&b, 0, sizeof(b));
  b.magic = MAGIC;
  int k = 0;
  setItem(b.it[k++], "Engine oil & filter",      "OIL CHANGE",   6000, 12);   // Audi: 10,000 / 1 yr; 5-7k for a tuned car
  setItem(b.it[k++], "Spark plugs",              "SPARK PLUGS", 50000, 72);   // Audi: 60,000 / 6 yr
  setItem(b.it[k++], "Cabin (pollen) filter",    "CABIN FILTER",20000, 24);
  setItem(b.it[k++], "Brake fluid",              "BRAKE FLUID",     0, 24);
  setItem(b.it[k++], "S tronic fluid & filter",  "S TRONIC FLUID",40000, 0);
  setItem(b.it[k++], "Rear sport diff fluid",    "REAR DIFF FLUID",40000, 0);
  setItem(b.it[k++], "Engine air filter",        "AIR FILTER",  60000, 0);
  setItem(b.it[k++], "Supercharger belt",        "SC BELT",     60000, 0);
  setItem(b.it[k++], "Tire rotation",            "TIRE ROTATION",10000, 0);
  b.n = (uint8_t)k;
}

static bool valid(const Book &b) {
  if (b.magic != MAGIC || b.n > MAX_ITEMS || b.nh > MAX_HIST) return false;
  for (int i = 0; i < b.n; i++) if (!memchr(b.it[i].name, 0, sizeof(b.it[i].name))) return false;
  return true;
}

// ---------------------------------------------------------------- due
enum Status { S_OFF = 0, S_UNKNOWN, S_OK, S_SOON, S_DUE };
struct Due {
  Status st = S_OFF;
  bool   haveMi = false, haveDays = false;
  long   leftMi = 0, leftDays = 0;   // negative = overdue by
  float  used = 0;                   // share of the interval used (0..1+), the larger of miles / time
};
static const long SOON_DAYS = 30;
static long soonMi(const Item &i) { long m = (long)i.intMi / 10; return m < 300 ? 300 : m; }   // 10 %, at least 300 mi
static const float DAYS_PER_MONTH = 30.4375f;

// curMi: odometer now (0 = unknown); today: days since 1970 (0 = clock not set)
static Due due(const Item &i, uint32_t curMi, uint32_t today) {
  Due d;
  if (!i.enabled) return d;
  d.st = S_UNKNOWN;
  if (i.intMi && i.lastMi && curMi) {
    d.haveMi = true;
    d.leftMi = (long)i.lastMi + (long)i.intMi - (long)curMi;
    float u = (float)((long)curMi - (long)i.lastMi) / (float)i.intMi;
    if (u > d.used) d.used = u;
  }
  if (i.intMo && i.lastDay && today) {
    d.haveDays = true;
    long dueDay = (long)i.lastDay + (long)(i.intMo * DAYS_PER_MONTH + 0.5f);
    d.leftDays = dueDay - (long)today;
    float u = (float)((long)today - (long)i.lastDay) / (i.intMo * DAYS_PER_MONTH);
    if (u > d.used) d.used = u;
  }
  if (!d.haveMi && !d.haveDays) return d;           // never entered (or no odometer / clock yet)
  bool overdue = (d.haveMi && d.leftMi <= 0) || (d.haveDays && d.leftDays <= 0);
  bool soon = (d.haveMi && d.leftMi <= soonMi(i)) || (d.haveDays && d.leftDays <= SOON_DAYS);
  d.st = overdue ? S_DUE : (soon ? S_SOON : S_OK);
  return d;
}

// The most pressing job for the pod: due before soon, then the least left. -1 = nothing to say.
// nDue = how many are due.
static int pressing(const Book &b, uint32_t curMi, uint32_t today, int &nDue) {
  int best = -1; nDue = 0; float bestUsed = -1; Status bestSt = S_OK;
  for (int k = 0; k < b.n; k++) {
    Due d = due(b.it[k], curMi, today);
    if (d.st == S_DUE) nDue++;
    if (d.st < S_SOON) continue;
    if (best < 0 || d.st > bestSt || (d.st == bestSt && d.used > bestUsed)) { best = k; bestSt = d.st; bestUsed = d.used; }
  }
  return best;
}

// The line under the badge at key-on, e.g. "OIL CHANGE IN 420 MI", "BRAKE FLUID DUE".
// Returns true if something is due (show it in amber). Empty when nothing is soon or due.
static bool bootLine(const Book &b, uint32_t curMi, uint32_t today, char *out, size_t n) {
  out[0] = 0;
  int nDue = 0, k = pressing(b, curMi, today, nDue);
  if (k < 0) return false;
  const Item &i = b.it[k];
  Due d = due(i, curMi, today);
  if (nDue > 1) { snprintf(out, n, "%d SERVICES DUE", nDue); return true; }
  if (d.st == S_DUE) { snprintf(out, n, "%s DUE", i.shortName); return true; }
  // soon: whichever limit is closer to running out
  bool byMi = d.haveMi && (!d.haveDays || (float)d.leftMi / (float)(i.intMi ? i.intMi : 1) <= (float)d.leftDays / (i.intMo * DAYS_PER_MONTH));
  if (byMi) snprintf(out, n, "%s IN %ld MI", i.shortName, d.leftMi);
  else snprintf(out, n, "%s IN %ld DAYS", i.shortName, d.leftDays);
  return false;
}

// ---------------------------------------------------------------- changes (the web page)
static void addHist(Book &b, int item, uint32_t day, uint32_t mi, const char *note) {
  if (b.nh < MAX_HIST) b.nh++;
  memmove(&b.h[1], &b.h[0], sizeof(Hist) * (b.nh - 1));
  Hist &h = b.h[0];
  memset(&h, 0, sizeof(h));
  h.day = day; h.mi = mi; h.item = (uint8_t)item;
  if (item >= 0 && item < b.n) snprintf(h.name, sizeof(h.name), "%s", b.it[item].name);
  snprintf(h.note, sizeof(h.note), "%s", note ? note : "");
}
// mark a job done on this day at these miles (either may be 0 = unknown)
static bool markDone(Book &b, int k, uint32_t day, uint32_t mi, const char *note) {
  if (k < 0 || k >= b.n) return false;
  if (day) b.it[k].lastDay = day;
  if (mi) b.it[k].lastMi = mi;
  addHist(b, k, day, mi, note);
  return true;
}
static int addItem(Book &b, const char *name, const char *shortName, uint32_t mi, uint16_t mo) {
  if (b.n >= MAX_ITEMS || !name || !*name) return -1;
  Item &i = b.it[b.n];
  setItem(i, name, shortName && *shortName ? shortName : name, mi, mo);
  i.builtin = 0; i.defMi = 0; i.defMo = 0;
  for (char *c = i.shortName; *c; c++) if (*c >= 'a' && *c <= 'z') *c -= 32;   // the pod's font is in capitals
  return b.n++;
}
// your own jobs only; the history keeps its entries (by name)
static bool delItem(Book &b, int k) {
  if (k < 0 || k >= b.n || b.it[k].builtin) return false;
  memmove(&b.it[k], &b.it[k + 1], sizeof(Item) * (b.n - k - 1));
  b.n--;
  for (int j = 0; j < b.nh; j++) {
    if (b.h[j].item == k) b.h[j].item = 255;
    else if (b.h[j].item > k && b.h[j].item != 255) b.h[j].item--;
  }
  return true;
}
static void toDefault(Item &i) { if (i.builtin) { i.intMi = (uint32_t)i.defMi * 100; i.intMo = i.defMo; } }
static bool delHist(Book &b, int j) {
  if (j < 0 || j >= b.nh) return false;
  memmove(&b.h[j], &b.h[j + 1], sizeof(Hist) * (b.nh - j - 1));
  b.nh--;
  return true;
}

// ---------------------------------------------------------------- odometer
static const float MI_PER_KM = 0.621371f;
static uint32_t kmToMi(uint32_t km) { return (uint32_t)(km * MI_PER_KM + 0.5f); }

}  // namespace svc
