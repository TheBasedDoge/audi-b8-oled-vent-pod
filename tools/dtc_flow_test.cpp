// Desktop test: the real obd_ble.h against a simulated ELM327 and car (tools/fakes_obd): reading and
// clearing trouble codes when the car is quick, slow, silent, refuses or is moving; the identifier
// finder sharing the adapter with the rest; and letting go of the adapter for a phone app.
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test -Itools/fakes_obd tools/dtc_flow_test.cpp -o dtc_flow_test && ./dtc_flow_test
#include "NimBLEDevice.h"
#include <map>
uint32_t fakeMs = 1000;
std::function<std::string(const std::string &)> fakeAdapter;
std::function<void()> fakeTick;
FakeNotify fakeNotify = nullptr;
#include "obd_ble.h"

static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-78s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }

// ---------------------------------------------------------------- the car
struct Ecu {
  uint16_t addr; bool present = true, silent = false;          // silent: awake, but answers no trouble-code request
  std::vector<uint16_t> stored, pending, perm, comesBack;
  int clearMs = 30; bool pendingMsg = false; int nrc = 0; bool silentAfterClear = false; bool lostAnswer = false, noFreeze = false;
};
struct Msg { uint32_t t; std::string s; };
struct Car { Ecu eng{0x7E0}, gbx{0x7E1}; int kmh = 0; bool clearSeen = false; } car;
struct Elm { uint16_t hdr = 0x7E0; int st = 200; bool adaptive = true; uint16_t cra = 0; } elm;
static std::vector<std::string> sent;                          // "hdr:cmd" of every request to the car

static std::string h2(int v) { char b[4]; snprintf(b, sizeof(b), "%02X", v); return b; }
static void ecuAnswer(Ecu &e, const std::string &c, std::vector<Msg> &out) {
  if (!e.present) return;
  auto list = [&](int sid, std::vector<uint16_t> &v) {
    if (e.silent) return;
    std::string s = h2(sid) + h2((int)v.size()); for (uint16_t d : v) s += h2(d >> 8) + h2(d & 255);
    out.push_back({15, s}); };
  if (c == "03") list(0x43, e.stored);
  else if (c == "07") list(0x47, e.pending);
  else if (c == "0A") list(0x4A, e.perm);
  else if (c == "04") {
    car.clearSeen = true;
    if (e.nrc) { out.push_back({15, "7F04" + h2(e.nrc)}); return; }
    if (e.pendingMsg) out.push_back({30, "7F0478"});
    if (!e.lostAnswer) out.push_back({(uint32_t)e.clearMs, "44"});
    e.stored = e.comesBack; e.pending.clear(); if (e.silentAfterClear) e.silent = true;
  }
  else if (c.size() == 6 && c.substr(0, 2) == "02" && e.addr == 0x7E0) {          // freeze frame (Mode 02)
    if (e.noFreeze || e.stored.empty()) return;                 // NO DATA
    std::string p = c.substr(2, 2), h = "42" + p + "00";
    static const std::map<std::string, std::string> ff = {{"00", "181B8003"}, {"20", "20020001"}, {"40", "04000000"}, {"04", "2A"}, {"05", "84"}, {"0C", "0BC4"}, {"0D", "00"},
      {"0F", "7A"}, {"11", "26"}, {"1F", "1518"}, {"23", "0170"}, {"2F", "66"}, {"46", "2D"}};
    if (p == "02") out.push_back({15, h + h2(e.stored[0] >> 8) + h2(e.stored[0] & 255)});
    else if (ff.count(p)) out.push_back({15, h + ff.at(p)});
  }
  else if (c == "010D" && e.addr == 0x7E0) out.push_back({15, "410D" + h2(car.kmh)});
  else if (c == "0101" && e.addr == 0x7E0) out.push_back({15, "4101" + h2((e.stored.empty() ? 0 : 0x80) + (int)e.stored.size()) + "07E100"});
  else if (c == "010C0D" && e.addr == 0x7E0) out.push_back({15, "410C0FA00D" + h2(car.kmh)});
  else if (c.substr(0, 2) == "22" && c.size() == 6) out.push_back({15, "62" + c.substr(2) + (e.addr == 0x7E0 ? "11" : "22")});
}
static std::string adapter(const std::string &cmd) {
  fakeMs += 10;
  if (cmd.substr(0, 2) == "AT") {
    if (cmd.substr(0, 4) == "ATSH") elm.hdr = (uint16_t)strtol(cmd.c_str() + 4, 0, 16);
    else if (cmd.substr(0, 5) == "ATCRA") elm.cra = (uint16_t)strtol(cmd.c_str() + 5, 0, 16);
    else if (cmd == "ATAT0") elm.adaptive = false; else if (cmd == "ATAT1" || cmd == "ATAT2") elm.adaptive = true;
    else if (cmd.substr(0, 4) == "ATST") { int v = (int)strtol(cmd.c_str() + 4, 0, 16); elm.st = v ? v * 4 : 200; }
    else if (cmd == "ATZ") { elm = Elm(); return "ELM327 v1.5\r>"; }
    return "OK\r\r>";
  }
  char b[60]; snprintf(b, sizeof(b), "%03X:%s", elm.hdr, cmd.c_str()); sent.push_back(b);
  std::string c = cmd; int count = 0; if (c.size() % 2) { count = c.back() - '0'; c.pop_back(); }
  std::vector<Msg> m;
  for (Ecu *e : {&car.eng, &car.gbx}) if ((elm.hdr == 0x7DF || elm.hdr == e->addr) && (!elm.cra || elm.cra == e->addr + 8)) ecuAnswer(*e, c, m);
  for (size_t i = 0; i < m.size(); i++) for (size_t j = i + 1; j < m.size(); j++) if (m[j].t < m[i].t) std::swap(m[i], m[j]);
  uint32_t last = 0; std::string out; int n = 0;                 // each answer has to come within the timeout of the one before
  for (Msg &x : m) { if (x.t - last > (uint32_t)elm.st) break; last = x.t; out += x.s + "\r"; if (++n == count) break; }
  fakeMs += last + (n && n == count ? 0 : elm.st);
  return (out.empty() ? "NO DATA\r" : out) + "\r>";
}
static void fresh0() {
  car = Car(); elm = Elm(); sent.clear(); fakeAdapter = adapter; fakeTick = nullptr;
  if (!obd::rxSem) obd::rxSem = xSemaphoreCreateBinary();
  if (!obd::client) { obd::client = new NimBLEClient; obd::client->setClientCallbacks(&obd::clientCB, false); }
  obd::client->up = true; obd::linkLost = false; obd::released = false; obd::enabled = true;
  static NimBLERemoteCharacteristic ch; obd::txChr = obd::rxChr = &ch; ch.subscribe(true, obd::onNotify);
  obd::ecuHeader = true; obd::useSuffix = true; obd::craSet = obd::fcSet = false; obd::state = obd::S_RUN;
  obd::supportedMask[0] = 0xFFFFFFFF; obd::dtcN = 0; obd::dtcAt = 0; obd::dtcReq = 0; obd::dtcState = obd::D_NONE;
  obd::val[obd::F_KMH] = 0; obd::valAt[obd::F_KMH] = fakeMs; obd::scanMode = obd::SC_IDLE; obd::scanReq = 0;
}
static bool is(int st) { if (obd::dtcState != st) printf("     state %d \"%s\", wanted %d\n", (int)obd::dtcState, obd::dtcMsg, st); return obd::dtcState == st; }

int main() {
  using namespace obd;
  printf("1. reading\n");
  fresh0(); car.eng.stored = {0x0302}; car.eng.pending = {0x0171}; car.gbx.stored = {0x0730};
  readDtcs(); expect(is(D_READ) && dtcN == 3, "stored, pending and gearbox codes all found");
  fresh0(); readDtcs(); expect(is(D_READ) && dtcN == 0, "both modules say none: no codes");
  fresh0(); car.eng.stored = {0x0302}; readDtcs(); car.eng.silent = car.gbx.silent = true; uint32_t at = dtcAt; fakeMs += 5000;
  readDtcs(); expect(is(D_FAIL), "nobody answers (NO DATA): not read, never \"no codes\"");
  expect(dtcN == 1 && dtcAt == at, "...and the last good read is kept");
  printf("2. clearing\n");
  fresh0(); car.eng.stored = {0x0302}; clearDtcs(); expect(is(D_CLEARED) && dtcN == 0, "a normal clear: cleared and checked");
  fresh0(); car.eng.stored = {0x0302}; car.eng.clearMs = 700; clearDtcs(); expect(is(D_CLEARED), "the engine takes 0.7 s to say yes: still seen as cleared");
  fresh0(); car.eng.stored = {0x0302}; car.eng.pendingMsg = true; car.eng.clearMs = 900; car.gbx.present = false; clearDtcs(); expect(is(D_CLEARED), "\"wait\" (7F 04 78) then yes 0.9 s later: cleared");
  fresh0(); car.eng.stored = {0x0302}; car.eng.nrc = 0x22; car.gbx.nrc = 0x22; clearDtcs(); expect(is(D_CLEARFAIL), "both refuse (7F 04 22): not cleared");
  fresh0(); car.eng.stored = car.eng.comesBack = {0x0302}; clearDtcs(); expect(is(D_CLEARLEFT) && dtcN == 1, "the code sets again straight away: came back");
  fresh0(); car.eng.stored = {0x0302}; car.eng.silentAfterClear = car.gbx.silentAfterClear = true; clearDtcs(); expect(is(D_UNCHECKED), "no answer to the check: \"not checked\", never \"cleared\"");
  fresh0(); car.eng.stored = {0x0302}; car.eng.lostAnswer = true; car.gbx.present = false; clearDtcs(); expect(is(D_CLEARED), "no answer to the clear, but the check finds nothing left: cleared");
  fresh0(); car.eng.stored = {0x0302}; car.eng.lostAnswer = true; car.gbx.present = false; car.eng.silentAfterClear = true; clearDtcs(); expect(is(D_UNSURE), "no answer to either: not known, says so");
  fresh0(); car.eng.stored = {0x0302}; car.gbx.stored = {0x0730}; car.gbx.nrc = 0x22; clearDtcs(); expect(is(D_CLEARPART) && dtcN == 1, "the engine clears, the gearbox refuses: not all cleared");
  fresh0(); car.gbx.present = false; readDtcs(); expect(is(D_READ) && dtcGap == GAP_GEARBOX, "a gearbox that doesn't answer is said with the result");
  fresh0(); car.eng.stored = {0x0302}; clearDtcs(); expect(elm.adaptive && elm.st == 200, "the adapter is back on its quick polling times afterwards");
  printf("3. only with the car stopped\n");
  fresh0(); car.kmh = 80; val[F_KMH] = 80; clearDtcs(); expect(is(D_CLEARFAIL) && !car.clearSeen, "moving: nothing sent");
  fresh0(); car.kmh = 80; val[F_KMH] = 0; fakeMs += 10000; clearDtcs(); expect(!car.clearSeen, "moving, but the last speed reading is 10 s old: nothing sent");
  printf("4. the identifier finder sharing the adapter\n");
  auto scanHeaders = [&](const char *want) { int bad = 0; for (auto &s : sent) if (s.substr(4, 2) == "22" && s.substr(0, 3) != want) bad++; return bad; };
  fresh0(); strcpy(scanReqHdr, "7E1"); scanReqFrom = 0x1000; scanReqTo = 0x1020; scanReq = 1;
  for (int i = 0; i < 5; i++) scanService();
  readDtcs(); for (int i = 0; i < 5; i++) scanService();
  expect(scanHeaders("7E1") == 0, "reading codes in the middle of a gearbox scan: the scan stays on the gearbox");
  fresh0(); scanReq = 1; for (int i = 0; i < 5; i++) scanService();
  scanReq = 4; scanService(); sent.clear(); runMode01("010C0D");
  expect(sent.size() && sent[0].substr(0, 3) == "7E0", "\"clear\" during a gearbox scan: polling goes back to the engine");
  fresh0(); strcpy(scanReqHdr, "7E1"); scanReq = 1; for (int i = 0; i < 5; i++) scanService();
  car.kmh = 40; fakeMs += 6000; for (int i = 0; i < 3; i++) scanService();
  expect(scanMode == SC_IDLE, "driving off during a scan ends it (every warning sleeps while it runs)");
  printf("5. letting go of the adapter\n");
  fresh0(); car.eng.present = car.gbx.present = false; int asked = 0;
  fakeAdapter = [&](const std::string &c) { if (++asked == 6) setReleased(true); return adapter(c); };
  uint32_t t0 = fakeMs; bool okp = probeCar();
  expect(!okp && asked == 6 && fakeMs - t0 < 1000, "released while looking for the car: stops at once, nothing more is sent");
  released = false;
  printf("6. the check engine light\n");
  fresh0(); fakeAdapter = adapter; car.eng.present = true; milAt = 0; fakeMs += 10; runMode01("0101"); expect(milAt && !milOn && milN == 0, "0101 with no codes: light off");
  car.eng.stored = {0x310B, 0x0302}; fakeMs += 10; runMode01("0101"); expect(milOn && milN == 2, "two stored codes: light on, 2 codes");
  printf("7. the check engine history\n");
  auto reset = [&] { fresh0(); celKey = celTryKey = celTries = 0; celTryAt = 0; celClean = false; celReady = false; milAt = 0; milOn = false; milN = 0; senderPsi = -9; val[F_LPFP] = 48; valAt[F_LPFP] = fakeMs; };
  auto ffOf = [&](int pid) { for (int i = 0; i < cel::FF_N; i++) if (cel::FF[i].pid == pid) return (celOut.ffHave >> i & 1) ? (int)celOut.ff[i] : -1; return -2; };
  // the polling loop itself, let go of after a while
  auto drive = [&](uint32_t ms, std::function<void(uint32_t)> at = nullptr) { uint32_t t0 = fakeMs;
    fakeAdapter = [=](const std::string &c) { if (at) at(fakeMs - t0); valAt[F_LPFP] = fakeMs; if (fakeMs - t0 > ms) { released = true; return std::string(""); } return adapter(c); };
    for (Slow &s : slowList) { s.misses = 0; s.last = 0; }
    pollLoop(); released = false; };
  auto countFreeze = [&] { int k = 0; for (auto &s : sent) if (s.substr(4, 6) == "020200") k++; return k; };
  reset(); car.eng.stored = {}; drive(60000, [&](uint32_t t) { if (t > 30000) car.eng.stored = {0x310B}; });
  expect(celReady && celOut.n == 1 && celOut.code[0] == 0x310B && celOut.ffCode == 0x310B, "a code appears while driving: read with its freeze frame");
  expect(ffOf(0x0C) == 0x0BC4 && ffOf(0x1F) == 5400 && ffOf(0x0F) == 0x7A && ffOf(0x2F) == 0x66 && ffOf(0x23) == 0x0170, "...rpm, 90 min running, intake, fuel level, rail pressure");
  expect(ffOf(0x0E) == -1 && ffOf(0x5C) == -1, "...readings the ECU doesn't list aren't asked for");
  expect(!(celOut.flags & cel::F_FIRST) && (celOut.flags & cel::F_MIL) && celOut.now[cel::N_LPFP] == 48, "...light on, new this drive, with the pod's own low side reading");
  expect(countFreeze() == 1, "...once, not at every look");
  { bool onlyReads = true; for (auto &s : sent) { std::string m = s.substr(4, 2); if (m != "01" && m != "02" && m != "03" && m != "07" && m != "0A" && m != "22" && m != "06") { onlyReads = false; printf("     sent %s\n", s.c_str()); } } expect(onlyReads, "...and nothing but read requests was sent"); }
  expect(elm.adaptive && elm.st == 200 && !curTarget, "...the adapter is back on its polling settings, on the engine");
  reset(); car.eng.stored = {0x310B}; drive(30000); expect(celReady && (celOut.flags & cel::F_FIRST), "already stored at the first look: says so");
  reset(); car.eng.stored = {0x310B}; senderPsi = 8; drive(40000); expect(!celReady && countFreeze() == 0, "on boost: waits");
  senderPsi = -9; drive(25000); expect(celReady, "...and is done after the pull");
  reset(); car.eng.stored = {0x310B}; { int ff = 0; cel::Rec first; bool got1 = false;
    fakeAdapter = nullptr; uint32_t t0 = fakeMs;
    for (Slow &s : slowList) { s.misses = 0; s.last = 0; }
    fakeAdapter = [&](const std::string &c) { valAt[F_LPFP] = fakeMs;
      if (fakeMs - t0 > 70000) { released = true; return std::string(""); }
      if (c.substr(0, 2) == "02" && c.size() == 6 && ++ff == 6) senderPsi = 9;      // the foot goes down in the middle of it
      if (celReady && !got1) { first = celOut; got1 = true; celReady = false; }
      if (got1 && senderPsi > 0 && fakeMs - t0 > 15000) senderPsi = -9;
      return adapter(c); };
    pollLoop(); released = false;
    expect(got1 && first.ffCode == 0x310B && __builtin_popcount(first.ffHave) < 6, "floored in the middle of it: stops, keeps what it has");
    expect(celReady && __builtin_popcount(celOut.ffHave) == 10, "...and gets the rest after the pull"); }
  reset(); car.eng.stored = {0x0302, 0x310B}; car.eng.noFreeze = true; car.gbx.stored = {0x0730}; drive(30000);
  expect(celReady && celOut.n == 3 && celOut.kind[2] == 16 && !celOut.ffCode && !celOut.ffHave, "no freeze frame: the codes are kept anyway, the gearbox's too");
  reset(); car.eng.stored = {0x310B}; runMode01("0101"); car.kmh = 0; val[F_KMH] = 0; dtcReq = 2; serviceDtcs();
  expect(celReady && celOut.ffCode == 0x310B && is(D_CLEARED), "a clear before it got round to it: saved first, then cleared");
  reset(); car.eng.stored = {0x310B}; car.eng.silent = true; milOn = true; milN = 1; milAt = fakeMs; for (int i = 0; i < 8; i++) { fakeMs += 31000; if (celDue(fakeMs)) captureCel(); }
  expect(!celReady && celTries == 5, "codes not answered: five tries, then it leaves it");
  printf(fails ? "%d FAILED\n" : "all trouble-code flow tests passed\n", fails);
  return fails != 0;
}
