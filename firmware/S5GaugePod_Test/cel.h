// =====================================================================
//  S5 Gauge Pod - check engine history
//
//  When the engine stores a trouble code, the OBD task reads the codes and the ECU's freeze frame
//  (Mode 02: what it saw when the fault set) and hands over one record; it's kept with the date, the
//  log number and the pod's own readings, so it's still there after the codes are cleared. The last
//  KEEP of them live in one small file, written whole to a second name and swapped in.
//
//  Plain C++ and C stdio, so tools/cel_test.cpp runs it on a PC.
// =====================================================================
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace cel {

static const uint32_t MAGIC = 0x314C4543;          // "CEL1"
static const int KEEP = 20, CODES = 10;
static const int16_t NONE = -32768;
enum : uint8_t { F_UNDATED = 1, F_FIRST = 2, F_MIL = 4, F_GONE = 8, F_MORE = 16 };
// F_FIRST: already stored when the pod first looked in this power-on, so its own readings are from then,
// not from when the fault set. F_GONE: no code stored any more (cleared, or it went by itself).

// freeze frame readings asked for, if the ECU has them: Mode 01 numbers and data bytes
struct Ff { uint8_t pid, len; };
static const Ff FF[] = {{0x04, 1}, {0x05, 1}, {0x06, 1}, {0x07, 1}, {0x08, 1}, {0x09, 1}, {0x0A, 1}, {0x0B, 1}, {0x0C, 2}, {0x0D, 1}, {0x0E, 1},
                        {0x0F, 1}, {0x11, 1}, {0x1F, 2}, {0x23, 2}, {0x2F, 1}, {0x33, 1}, {0x42, 2}, {0x46, 1}, {0x59, 2}, {0x5C, 1}};
static const int FF_N = sizeof(FF) / sizeof(FF[0]);
// the pod's own readings then
enum Now { N_RPM, N_KMH, N_CLT, N_OIL, N_IAT, N_LPFP, N_HPFP, N_HPSET, N_BAT100, N_AMB, N_PSI10, N_RUNMIN, N_N };

#pragma pack(push, 1)
struct Rec {
  uint32_t when, goneWhen, odoKm, ms;              // epoch s (0 = no clock yet); ms = millis() when it was read
  uint16_t boot, logNo;                            // power-on count; the drive log it's in (0 = none)
  uint8_t  flags, n, milN, pad;                    // n codes kept, milN = how many the ECU says are stored
  uint16_t code[CODES];
  uint8_t  kind[CODES];                            // 0 stored, 1 pending, 2 permanent; + 16 = the gearbox
  uint16_t ffCode;                                 // the code the freeze frame belongs to (0 = no freeze frame)
  uint32_t ffHave;                                 // which of FF[] came back
  uint16_t ff[FF_N];                               // raw: A, or A*256+B
  int16_t  now[N_N];
};
struct Book { uint32_t magic; uint16_t recSize, n; Rec r[KEEP]; };   // newest first
#pragma pack(pop)

static inline void blank(Rec &r) { memset(&r, 0, sizeof(r)); for (int16_t &x : r.now) x = NONE; }
static inline void begin(Book &b) { memset(&b, 0, sizeof(b)); b.magic = MAGIC; b.recSize = sizeof(Rec); }

// every stored code of a is in b
static bool within(const Rec &a, const Rec &b) {
  for (int i = 0; i < a.n; i++) {
    if (a.kind[i] & 15) continue;                  // pending and permanent ones come and go by themselves
    bool found = false;
    for (int j = 0; j < b.n; j++) if (b.code[j] == a.code[i] && b.kind[j] == a.kind[i]) found = true;
    if (!found) return false;
  }
  return true;
}
static int bits(uint32_t v) { int k = 0; for (; v; v &= v - 1) k++; return k; }
// 1 = added, 2 = the newest one completed (its freeze frame was missing or cut short), 0 = already there. The same codes
// are still stored at the next key-on, and the next: that's one fault, not one a day.
static int add(Book &b, const Rec &r) {
  if (b.n && !(b.r[0].flags & F_GONE) && within(r, b.r[0])) {
    if (r.ffCode && (!b.r[0].ffCode || (r.ffCode == b.r[0].ffCode && bits(r.ffHave) > bits(b.r[0].ffHave)))) { b.r[0].ffCode = r.ffCode; b.r[0].ffHave = r.ffHave; memcpy(b.r[0].ff, r.ff, sizeof(r.ff)); return 2; }
    return 0;
  }
  memmove(&b.r[1], &b.r[0], sizeof(Rec) * (KEEP - 1));
  b.r[0] = r;
  if (b.n < KEEP) b.n++;
  return 1;
}
// the ECU has no stored codes any more
static bool gone(Book &b, uint32_t when) {
  bool any = false;
  for (int i = 0; i < b.n; i++) if (!(b.r[i].flags & F_GONE)) { b.r[i].flags |= F_GONE; b.r[i].goneWhen = when; any = true; }
  return any;
}
// the clock arrived: date this power-on's records back from now
static int date(Book &b, uint16_t boot, uint32_t epochNow, uint32_t msNow) {
  int k = 0;
  for (int i = 0; i < b.n; i++) {
    Rec &r = b.r[i];
    if (!(r.flags & F_UNDATED) || r.boot != boot || r.ms > msNow) continue;
    r.when = epochNow - (msNow - r.ms) / 1000; r.flags &= (uint8_t)~F_UNDATED; k++;
  }
  return k;
}

static bool readBook(const char *path, Book &b) {
  FILE *f = fopen(path, "rb"); if (!f) return false;
  bool ok = fread(&b, sizeof(b), 1, f) == 1 && b.magic == MAGIC && b.recSize == sizeof(Rec) && b.n <= KEEP;
  fclose(f);
  for (int i = 0; ok && i < b.n; i++) if (b.r[i].n > CODES) ok = false;
  return ok;
}
// the finished copy stands in if the power went between removing the old file and renaming the new one
static bool load(const char *path, const char *tmp, Book &b) {
  if (readBook(path, b) || readBook(tmp, b)) return true;
  begin(b); return false;
}
static bool save(const char *path, const char *tmp, const Book &b) {
  FILE *f = fopen(tmp, "wb"); if (!f) return false;
  bool ok = fwrite(&b, sizeof(b), 1, f) == 1;
  ok = fclose(f) == 0 && ok;
  if (!ok) { remove(tmp); return false; }
  remove(path);
  return rename(tmp, path) == 0;
}

}  // namespace cel
