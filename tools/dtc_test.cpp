// Desktop test for trouble codes: obd_parse.h parseDtcs / parseClear and dtc_names.h.
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test tools/dtc_test.cpp -o dtc_test && ./dtc_test
#include <stdio.h>
#include <string.h>
#include "obd_parse.h"
#include "dtc_names.h"
static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-64s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }
static bool codes(const char *reply, uint8_t mode, const char *want) {
  uint16_t raw[16]; int n = obdp::parseDtcs(reply, mode, raw, 16);
  char got[128] = "", c[8];
  if (n < 0) strcpy(got, "none-answered");
  for (int i = 0; i < n; i++) { dtcn::text(raw[i], c); if (i) strcat(got, " "); strcat(got, c); }
  if (strcmp(got, want)) printf("     got \"%s\", want \"%s\"\n", got, want);
  return !strcmp(got, want);
}

int main() {
  printf("1. Mode 03 / 07 / 0A replies\n");
  expect(codes("4300\r\r>", 3, ""), "no codes (43 00)");
  expect(codes("NO DATA\r\r>", 7, "none-answered"), "NO DATA = not answered, never \"none\"");
  expect(codes("430203020171\r", 3, "P0302 P0171"), "two codes with a count byte (CAN)");
  expect(codes("4301C100\r", 3, "U0100"), "a network code (U0100)");
  expect(codes("47010302\r", 7, "P0302"), "pending (47)");
  expect(codes("4A0121870000\r", 10, "P2187"), "permanent (4A)");
  expect(codes("00A\r0:430403020301\r1:21871261000000\r\r>", 3, "P0302 P0301 P2187 P1261"), "four codes over two frames");
  expect(codes("SEARCHING...\r43010420\r", 3, "P0420"), "SEARCHING... ignored");
  expect(codes("430103020000\r43010302\r", 3, "P0302"), "two ECUs, same code once");
  expect(codes("?\r\r>", 3, "none-answered"), "? = nothing usable");
  expect(codes("7F0311\r", 3, "none-answered"), "a refusal = nothing usable");
  expect(codes("43010302\r", 7, "none-answered"), "a 43 line when asking 07: not this mode");
  printf("2. Mode 04 replies\n");
  auto cl = [](const char *r, int y, int n, int w) { obdp::ClearReply c = obdp::parseClear(r); return c.yes == y && c.no == n && c.wait == w; };
  expect(cl("44\r\r>", 1, 0, 0), "44 = cleared");
  expect(cl("44\r44\r\r>", 2, 0, 0), "two modules said yes");
  expect(cl("44\r7F0422\r\r>", 1, 1, 0), "one yes, one refusal");
  expect(cl("7F0478\r44\r\r>", 1, 0, 1), "7F 04 78 = wait, then yes");
  expect(cl("7F0422\r\r>", 0, 1, 0), "7F 04 22 (engine running) = refused");
  expect(cl("NO DATA\r>", 0, 0, 0), "no answer = neither");
  printf("3. names\n");
  char c[8];
  dtcn::text(0x0302, c); expect(!strcmp(c, "P0302"), "0x0302 -> P0302");
  dtcn::text(0xC100, c); expect(!strcmp(c, "U0100"), "0xC100 -> U0100");
  dtcn::text(0x4123, c); expect(!strcmp(c, "C0123"), "0x4123 -> C0123");
  dtcn::text(0x8A0F, c); expect(!strcmp(c, "B0A0F"), "0x8A0F -> B0A0F");
  expect(dtcn::name(0x0302) && !strcmp(dtcn::name(0x0302), "CYL 2 MISFIRE"), "P0302: CYL 2 MISFIRE");
  expect(dtcn::name(0x2187) && !strcmp(dtcn::name(0x2187), "LEAN AT IDLE B1"), "P2187: LEAN AT IDLE B1");
  expect(dtcn::name(0xC101) != nullptr, "U0101 listed");
  dtcn::text(0x310B, c); expect(!strcmp(c, "P310B") && dtcn::name(0x310B), "P310B (Audi: low side fuel pressure): listed");
  expect(dtcn::name(0x1261) == nullptr, "P1261 (maker's code): not listed");
  bool sorted = true;
  for (int i = 1; i < dtcn::N_NAMES; i++) if (dtcn::NAMES[i].raw <= dtcn::NAMES[i - 1].raw) { sorted = false; printf("     out of order at %d (0x%04X)\n", i, dtcn::NAMES[i].raw); }
  expect(sorted, "the list is sorted (binary search)");
  bool shortEnough = true;
  for (int i = 0; i < dtcn::N_NAMES; i++) if (strlen(dtcn::NAMES[i].text) > 28) { shortEnough = false; printf("     too long: %s\n", dtcn::NAMES[i].text); }
  expect(shortEnough, "every name fits one line on the pod (28 characters)");
  printf(fails ? "%d FAILED\n" : "all trouble-code tests passed\n", fails);
  return fails != 0;
}
