// Desktop test for the check engine history (firmware/S5GaugePod_Test/cel.h).
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/cel_test.cpp -o cel_test && ./cel_test
#include <cstdio>
#include <initializer_list>
#include "cel.h"
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-70s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }
static cel::Rec rec(std::initializer_list<uint16_t> codes, uint16_t ff = 0, uint8_t kind = 0) {
  cel::Rec r; cel::blank(r); for (uint16_t c : codes) { r.code[r.n] = c; r.kind[r.n++] = kind; } r.ffCode = ff; r.milN = r.n; return r; }
int main() {
  const char *P = "cel_test.bin", *T = "cel_test.tmp"; remove(P); remove(T);
  static cel::Book b, c;
  expect(!cel::load(P, T, b) && b.n == 0, "no file yet: empty");
  expect(cel::add(b, rec({0x310B})) == 1 && b.n == 1, "a first code: kept");
  expect(cel::add(b, rec({0x310B})) == 0 && b.n == 1, "the same code at the next key-on: not again");
  expect(cel::add(b, rec({0x310B}, 0x310B)) == 2 && b.r[0].ffCode == 0x310B, "...but its freeze frame is added if it was missing");
  { cel::Rec r = rec({0x310B}, 0x310B); r.ffHave = 0x0F; r.now[0] = 1; expect(cel::add(b, r) == 2 && b.r[0].ffHave == 0x0F && b.r[0].now[0] == cel::NONE, "...and the rest of one that was cut short (the pod's own readings stay)");
    r.ffHave = 0x03; expect(cel::add(b, r) == 0 && b.r[0].ffHave == 0x0F, "a shorter one doesn't replace it"); }
  expect(cel::add(b, rec({0x0302, 0x310B}, 0x0302)) == 1 && b.n == 2 && b.r[0].n == 2, "a second code joins: a new entry, newest first");
  expect(cel::add(b, rec({0x310B})) == 0, "one of the two goes: nothing new");
  { cel::Rec r = rec({0x310B, 0x0302}); r.kind[r.n] = 1; r.code[r.n++] = 0x0171; expect(cel::add(b, r) == 0, "a pending code alongside, other order: nothing new"); }
  { cel::Rec r = rec({0x0302}); r.kind[0] = 16; expect(cel::add(b, r) == 1, "the same number from the gearbox: a different code"); }
  expect(cel::gone(b, 1766400000) && (b.r[0].flags & cel::F_GONE) && b.r[0].goneWhen == 1766400000 && !cel::gone(b, 5), "cleared: marked once, with the time");
  expect(cel::add(b, rec({0x310B})) == 1, "the same code after a clear: a new entry");
  { cel::Rec r = rec({0x0171}); r.flags = cel::F_UNDATED; r.boot = 7; r.ms = 5000; cel::add(b, r); r = rec({0x0174}); r.flags = cel::F_UNDATED; r.boot = 6; r.ms = 5000; cel::add(b, r); }
  expect(cel::date(b, 7, 1766400100, 65000) == 1 && b.r[1].when == 1766400040 && b.r[0].when == 0, "dated once the clock arrives, this power-on only");
  expect(cel::save(P, T, b) && cel::load(P, T, c) && !memcmp(&b, &c, sizeof b), "saved and read back");
  rename(P, T); expect(cel::load(P, T, c) && c.n == b.n, "power lost between the two renames: the finished copy is used");
  cel::save(P, T, b); { FILE *f = fopen(P, "r+b"); fseek(f, 0, SEEK_SET); fputc(0, f); fclose(f); } expect(!cel::load(P, T, c) && c.n == 0, "a damaged file: starts empty, doesn't crash");
  for (int i = 0; i < 40; i++) cel::add(b, rec({(uint16_t)(0x0400 + i)}));
  expect(b.n == cel::KEEP && b.r[0].code[0] == 0x0427, "the newest 20 are kept");
  remove(P); remove(T);
  printf(fails ? "%d FAILED\n" : "all check engine history tests passed\n", fails); return fails != 0;
}
