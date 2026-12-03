// Desktop test for firmware/S5GaugePod_Test/drive_sum.h (drive summaries for the Logs tab).
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/drive_sum_test.cpp -o drive_sum_test
//        ./drive_sum_test                 the built-in checks
//        ./drive_sum_test log_0151.csv    the summary of a real log
#include <stdio.h>
#include <string>
#include "drive_sum.h"
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-60s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }

static dsum::Sum ofFile(const char *path) {
  dsum::Acc a; FILE *f = fopen(path, "r"); char l[1024];
  if (!f) { printf("can't open %s\n", path); return dsum::Sum(); }
  while (fgets(l, sizeof(l), f)) dsum::line(a, l);
  fclose(f);
  return dsum::finish(a);
}

int main(int argc, char **argv) {
  if (argc > 1) {
    for (int i = 1; i < argc; i++) {
      dsum::Sum s = ofFile(argv[i]); char out[160]; dsum::format(argv[i], s, out, sizeof(out));
      printf("%s: %lu min, %.1f mi, %u pulls, peak %.1f psi, %u rpm, warnings \"%s\" (%lu rows)\n", argv[i], (unsigned long)s.secs / 60,
             s.miles, s.pulls, s.peak, s.maxRpm, s.warn, (unsigned long)s.rows);
    }
    return 0;
  }
  printf("1. a made-up drive: 10 min at 60 km/h, two pulls, a short blip, two knock warnings and a lean one\n");
  dsum::Acc a;
  std::string h = "ms,psi,peak_psi,rpm,speed_kmh,pedal_pct,warning\n";
  dsum::line(a, &h[0]);
  for (uint32_t t = 0; t <= 600000; t += 100) {
    float psi = -9, ped = 15; const char *w = "";
    if ((t >= 100000 && t < 104000) || (t >= 300000 && t < 303000)) { psi = 14; ped = 95; }   // pulls
    if (t >= 400000 && t < 400800) { psi = 9; ped = 90; }                                      // a blip: too short
    if (t >= 101000 && t < 107000) w = "KNOCK -3.4\xc2\xb0 CYL 2";
    if (t >= 302000 && t < 306000) w = "KNOCK -3.8\xc2\xb0 CYL 2";
    if (t >= 500000 && t < 501000) w = "LEAN 13.1 B1";
    char l[120]; snprintf(l, sizeof(l), "%lu,%.2f,0,%d,60,%.0f,%s\n", (unsigned long)t, psi, psi > 0 ? 6500 : 2200, ped, w);
    dsum::line(a, l);
  }
  char cut[] = "600100,-9.1,0,2";                         // the last line, cut by the power going
  dsum::line(a, cut);
  dsum::Sum s = dsum::finish(a);
  expect(s.secs == 600, "10 minutes (the cut line still counts its time)");
  expect(s.miles > 6.1f && s.miles < 6.3f, "about 6.2 miles");
  expect(s.pulls == 2, "two pulls (the 0.8 s blip isn't one)");
  expect(s.peak > 13.9f && s.peak < 14.1f && s.maxRpm == 6500, "peak 14 psi, 6,500 rpm");
  printf("     warnings \"%s\"\n", s.warn);
  expect(!strcmp(s.warn, "KNOCK x2, LEAN"), "warnings: KNOCK x2, LEAN");
  printf("2. the index line, there and back\n");
  char out[160]; dsum::format("log_0151.csv", s, out, sizeof(out));
  printf("     %s", out);
  char nm[24]; dsum::Sum b;
  expect(dsum::parse(out, nm, sizeof(nm), b) && !strcmp(nm, "log_0151.csv") && b.secs == 600 && b.pulls == 2 && !strcmp(b.warn, "KNOCK x2, LEAN"), "read back the same");
  expect(!dsum::parse("rubbish\n", nm, sizeof(nm), b), "a line that isn't one: refused");
  printf(fails ? "%d FAILED\n" : "all drive summary tests passed\n", fails);
  return fails ? 1 : 0;
}
