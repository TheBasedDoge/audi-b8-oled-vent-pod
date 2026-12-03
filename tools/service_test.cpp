// Desktop test for firmware/S5GaugePod_Test/service.h (the maintenance minder).
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/service_test.cpp -o service_test && ./service_test
#include <stdio.h>
#include "service.h"
using namespace svc;
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-64s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }
static int find(const Book &b, const char *name) { for (int i = 0; i < b.n; i++) if (!strcmp(b.it[i].name, name)) return i; return -1; }

int main() {
  Book b; defaults(b);
  printf("1. defaults\n");
  expect(valid(b) && b.n == 9, "nine jobs, valid");
  int oil = find(b, "Engine oil & filter"), plugs = find(b, "Spark plugs"), brake = find(b, "Brake fluid");
  expect(oil >= 0 && b.it[oil].intMi == 6000 && b.it[oil].intMo == 12, "oil: 6,000 mi or 12 months");
  expect(plugs >= 0 && b.it[plugs].intMi == 50000, "spark plugs: 50,000 mi");
  expect(brake >= 0 && b.it[brake].intMi == 0 && b.it[brake].intMo == 24, "brake fluid: 24 months only");
  expect(find(b, "Wiper blades") < 0, "no wiper blades");
  expect(sizeof(Book) < 4000, "fits the settings memory");
  printf("     sizes: item %zu, history entry %zu, all %zu bytes\n", sizeof(Item), sizeof(Hist), sizeof(Book));

  printf("2. due by miles or months, whichever first\n");
  const uint32_t today = 20425;                     // 2025-12-03
  expect(due(b.it[oil], 74600, today).st == S_UNKNOWN, "never entered: unknown");
  markDone(b, oil, today - 100, 72000, "Liqui Moly 5W-40");
  Due d = due(b.it[oil], 74600, today);
  expect(d.st == S_OK && d.leftMi == 3400 && d.haveDays, "2,600 mi and 100 days in: ok, 3,400 mi left");
  d = due(b.it[oil], 77500, today);
  expect(d.st == S_SOON && d.leftMi == 500, "500 mi left: soon (10 % of 6,000 = 600)");
  d = due(b.it[oil], 78100, today);
  expect(d.st == S_DUE && d.leftMi == -100, "100 mi over: due");
  d = due(b.it[oil], 73000, today + 250);   // 350 days after it was done
  expect(d.st == S_SOON && d.leftDays <= 30, "few miles but 11 months on: soon by time");
  d = due(b.it[oil], 73000, today + 300);
  expect(d.st == S_DUE, "12 months passed: due by time");
  expect(due(b.it[oil], 0, 0).st == S_UNKNOWN, "no odometer and no clock yet: unknown, not due");
  b.it[oil].enabled = 0;
  expect(due(b.it[oil], 90000, today).st == S_OFF, "switched off: never due");
  b.it[oil].enabled = 1;

  printf("3. the line at key-on\n");
  char line[48];
  bool warn = bootLine(b, 74600, today, line, sizeof(line));
  expect(!warn && line[0] == 0, "nothing soon: no line");
  warn = bootLine(b, 77580, today, line, sizeof(line));
  printf("     \"%s\"\n", line);
  expect(!warn && !strcmp(line, "OIL CHANGE IN 420 MI"), "oil soon: OIL CHANGE IN 420 MI (dim)");
  markDone(b, brake, today - 740, 0, "");
  warn = bootLine(b, 77580, today, line, sizeof(line));
  printf("     \"%s\"\n", line);
  expect(warn && !strcmp(line, "BRAKE FLUID DUE"), "brake fluid 2 years old: BRAKE FLUID DUE (amber), before oil soon");
  warn = bootLine(b, 78200, today, line, sizeof(line));
  expect(warn && !strcmp(line, "2 SERVICES DUE"), "oil and brake fluid both due: 2 SERVICES DUE");

  printf("4. history, your own jobs\n");
  expect(b.nh == 2 && b.h[0].item == brake && !strcmp(b.h[1].note, "Liqui Moly 5W-40"), "two entries, newest first, note kept");
  int pcv = addItem(b, "PCV valve", "pcv valve", 60000, 0);
  expect(pcv == 9 && !strcmp(b.it[pcv].shortName, "PCV VALVE") && !b.it[pcv].builtin, "own job added, short name in capitals");
  markDone(b, pcv, today, 74000, "");
  expect(!delItem(b, plugs), "a default job can't be deleted (only switched off)");
  expect(delItem(b, pcv) && b.n == 9 && b.h[0].item == 255 && !strcmp(b.h[0].name, "PCV valve"), "own job deleted: its history keeps the name");
  for (int i = 0; i < 40; i++) markDone(b, oil, today, 74000 + i, "");
  expect(b.nh == MAX_HIST && b.h[0].mi == 74039, "history capped at 30, newest kept");
  b.it[plugs].intMi = 30000; toDefault(b.it[plugs]);
  expect(b.it[plugs].intMi == 50000, "back to default interval");
  expect(delHist(b, 0) && b.nh == MAX_HIST - 1, "history entry deleted");
  expect(kmToMi(118636) == 73717, "odometer: 118,636 km = 73,717 mi (as on the dash)");

  printf(fails ? "%d FAILED\n" : "all service tests passed\n", fails);
  return fails ? 1 : 0;
}
