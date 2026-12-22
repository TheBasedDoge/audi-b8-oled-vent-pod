// Desktop test: the damper test in obd_ble.h against a simulated ELM327 and damper module (VW TP2.0):
// a good link, a slow one, an adapter that can't, a module that isn't there, and how it ends. The
// module enforces its rules: sequence numbers, and an acknowledge within the agreed time or it sends
// the frame again and finally closes the channel.
// build: g++ -std=c++17 -O1 -Ifirmware/S5GaugePod_Test -Itools/fakes_obd tools/damper_test.cpp -o damper_test && ./damper_test
#include "NimBLEDevice.h"
uint32_t fakeMs = 1000;
std::function<std::string(const std::string &)> fakeAdapter;
std::function<void()> fakeTick;
FakeNotify fakeNotify = nullptr;
#include "obd_ble.h"
#include <cmath>

static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-78s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) fails++; }

struct Cfg { int ble = 45; bool knowsPB = true, module = true; int kwpMs = 25; int spikeEvery = 0, spikeMs = 0; int silentAfter = -1; bool countWorks = true; bool pending = false; } cfg;
struct Elm { uint16_t hdr = 0x7DF, cra = 0; int st = 200; bool raw = false, cfc = true, caf = true, pb = false; } elm;
struct Module {                                                  // the damper module
  bool open = false, params = false, session = false; int rx = 0, tx = 0; int t1 = 100;
  std::string last; uint32_t lastAt = 0; bool waiting = false; int closes = 0, badSeq = 0, lateAcks = 0, reads = 0; bool sawFC = false;
} mod;
static int cmds = 0, engAsked = 0; static std::string wentWrong;
static std::string h2(int v) { char b[4]; snprintf(b, sizeof(b), "%02X", v & 255); return b; }
static std::vector<std::string> frames(const std::string &payload) {   // payload hex (with its length in front) -> TP2.0 frames
  std::vector<std::string> f; for (size_t i = 0; i < payload.size(); i += 14) { bool last = i + 14 >= payload.size(); f.push_back(h2((last ? 0x10 : 0x20) | mod.tx) + payload.substr(i, 14)); mod.tx = (mod.tx + 1) & 15; }
  mod.last = f.back(); mod.waiting = true; return f; }
static std::string pay(const std::string &d) { return h2((int)d.size() / 2 >> 8) + h2((int)d.size() / 2) + d; }

static std::string adapter(const std::string &cmd) {
  int ble = cfg.ble; if (cfg.spikeEvery && ++cmds % cfg.spikeEvery == 0) ble += cfg.spikeMs;
  fakeMs += ble / 2;                                             // over Bluetooth to the adapter
  auto back = [&](const std::string &s) { fakeMs += ble - ble / 2; return s + "\r>"; };
  if (cmd.substr(0, 2) == "AT") {
    if (cmd == "ATZ") { elm = Elm(); return back("ELM327 v1.5\r"); }
    if (cmd.substr(0, 4) == "ATPB") { if (!cfg.knowsPB) return back("?\r"); elm.pb = cmd == "ATPBC001"; }
    else if (cmd == "ATSPB") elm.raw = elm.pb; else if (cmd.substr(0, 4) == "ATSP") elm.raw = false;
    else if (cmd == "ATCAF0") elm.caf = false; else if (cmd == "ATCFC0") elm.cfc = false;
    else if (cmd.substr(0, 4) == "ATSH") elm.hdr = (uint16_t)strtol(cmd.c_str() + 4, 0, 16);
    else if (cmd.substr(0, 5) == "ATCRA") elm.cra = (uint16_t)strtol(cmd.c_str() + 5, 0, 16);
    else if (cmd.substr(0, 4) == "ATST") elm.st = (int)strtol(cmd.c_str() + 4, 0, 16) * 4;
    return back("OK\r");
  }
  std::string c = cmd; int count = 0;
  if (c.size() % 2) { count = c.back() >= 'A' ? c.back() - 'A' + 10 : c.back() - '0'; c.pop_back(); }
  std::vector<std::pair<uint32_t, std::string>> m;               // answers: ms after the request, frame
  if (!elm.raw || elm.caf) {                                     // normal mode: the engine
    if (elm.hdr == 0x7E0 || elm.hdr == 0x7DF) { if (c == "0100") m.push_back({10, "4100BE3FA813"}); if (c == "010C0D") m.push_back({10, "410C0FA00D28"}); }
  } else if (elm.hdr == 0x7E0) {
    engAsked++; if (c.size() != 16) wentWrong = "an engine frame that isn't 8 bytes: " + c;
    if (elm.cra == 0x7E8) { if (c.substr(0, 8) == "03010C0D") m.push_back({10, "06410C0FA00D28AA"}); else if (c.substr(0, 6) == "020105") m.push_back({10, "0341057B AAAAAAAA"}); else if (c.substr(0, 8) == "032220A1") m.push_back({12, "046220A182AAAAAA"}); }
    for (auto &x : m) { std::string y; for (char ch : x.second) if (ch != ' ') y += ch; x.second = y; }
  } else if (cfg.module && elm.hdr == 0x200 && c == "0CC00010000301") {
    mod = Module(); mod.open = true; if (elm.cra == 0x20C) { if (!count) { fakeMs += 3000; return ""; } m.push_back({5, "00D00003400701"}); }
  } else if (elm.hdr == 0x740 && mod.open) {
    int b0 = (int)strtol(c.substr(0, 2).c_str(), 0, 16), op = b0 >> 4;
    if (mod.waiting && fakeMs - mod.lastAt > (uint32_t)mod.t1 && c[0] == 'B') { mod.lateAcks++; }
    bool dead = mod.waiting && fakeMs - mod.lastAt > (uint32_t)mod.t1 * 5;
    if (dead) { mod.open = false; mod.closes++; m.push_back({1, "A8"}); }
    else if (b0 == 0xA0) { mod.params = true; int t = strtol(c.substr(4, 2).c_str(), 0, 16); mod.t1 = t == 0x8A ? 100 : t == 0x94 ? 200 : 500; m.push_back({5, "A10F8AFF4AFF"}); }
    else if (b0 == 0xA8) mod.open = false;
    else if (op == 0xB) {
      if ((b0 & 15) != mod.tx) { mod.badSeq++; }
      if (cfg.pending && mod.last.size() && mod.last.find("7F2178") != std::string::npos && count) { mod.waiting = false; uint32_t t = 60; for (auto &f : frames(pay("610A180C5E180C5C180C5D180C5C250000250000250000250000"))) m.push_back({t += 10, f}); }
      else mod.waiting = false;
    } else if (op == 1 && mod.params) {
      if ((b0 & 15) != mod.rx) { mod.badSeq++; mod.open = false; m.push_back({1, "A8"}); }
      else {
        mod.rx = (mod.rx + 1) & 15; m.push_back({4, "B" + h2(mod.rx).substr(1)});
        std::string d = c.substr(6), a;
        if (d == "1089") a = "5089";
        else { mod.reads++; if (cfg.silentAfter >= 0 && mod.reads > cfg.silentAfter) { cfg.module = false; mod.open = false; a = ""; }
          else if (cfg.pending && d == "210A" && mod.reads == 3) a = "7F2178";
          else if (d == "210A") a = "610A180C5E180C5C180C5D180C5C250000250000250000250000";
          else if (d == "2103") a = "610317804C178074178052178076250000250000250000250000";
          else if (d == "2114") a = "6114080A032500C2080A02250000250000250000250000250000";
          else if (d == "213F") a = "613F05647D05647B250000250000250000250000250000250000"; }
        if (a.size()) { uint32_t t = cfg.kwpMs; for (auto &f : frames(pay(a))) m.push_back({t += 10, f}); }
      }
    }
  }
  // a frame waiting for its acknowledge is sent again every t1, five times, then the channel closes: seen
  // only if the adapter is still listening (a late acknowledge is taken until then)
  if (mod.waiting && mod.open && !m.empty() && m.back().second == mod.last) { uint32_t t = m.back().first; for (int i = 0; i < 5; i++) m.push_back({t += mod.t1, mod.last}); m.push_back({t + mod.t1, "A8"}); }
  std::string out; uint32_t last = 0; int n = 0; if (!cfg.countWorks) count = 0;
  for (auto &x : m) { if (x.first - last > (uint32_t)elm.st) break; last = x.first; out += x.second + "\r"; n++;
    if (elm.cfc && elm.raw && x.second[0] == '1') { mod.sawFC = true; mod.open = false; }   // the adapter's own flow control upsets it
    if (count && n == count) break; }
  if (out.size() >= 3 && out.substr(out.size() - 3) == "A8\r" && mod.waiting) { mod.open = false; mod.closes++; }
  mod.lastAt = fakeMs + last;
  fakeMs += last + (count && n == count ? 0 : elm.st);
  return back(out.empty() ? "NO DATA\r" : out);
}
static void setup0() {
  cfg = Cfg(); elm = Elm(); mod = Module(); cmds = engAsked = 0; wentWrong = ""; fakeAdapter = adapter; fakeTick = nullptr;
  using namespace obd;
  if (!rxSem) rxSem = xSemaphoreCreateBinary();
  if (!client) { client = new NimBLEClient; client->setClientCallbacks(&clientCB, false); }
  client->up = true; linkLost = false; released = false; enabled = true; senderPsi = -10; state = S_RUN;
  static NimBLERemoteCharacteristic ch; txChr = rxChr = &ch; ch.subscribe(true, onNotify);
  for (int i = 0; i < F_N; i++) valAt[i] = 0;
}
static double perSec(const obd::DampPart &p) { return p.ms ? p.reads * 1000.0 / p.ms : 0; }
static void show() { using namespace obd; printf("     \"%s\": %u + %u readings, %.1f / %.1f a second, %u drops, %u resent, %u cut short, t1 %02X, answer %u ms\n", dampMsg,
  damp.part[0].reads, damp.part[1].reads, perSec(damp.part[0]), perSec(damp.part[1]), damp.drops, damp.resends, damp.late, damp.t1, damp.part[0].reads ? damp.part[0].ansSum / damp.part[0].reads : 0); }

int main() {
  using namespace obd;
  printf("1. frames and blocks (the car's own answers)\n");
  { uint8_t code; expect(tp20::parseOpen("00D00003400701\r", 0x300, code) == 0x740, "opening: the module listens on 740");
    expect(tp20::parseOpen("00D8000000000 1\r00D80000000001\r", 0x300, code) == 0 && code == 0xD8, "D8 = refused");
    tp20::Rx m; m.feed("B1\r20001A610A180C5E\r21180C5C180C5D18\r220C5C2500002500\r1300250000250000\r");
    expect(m.whole() && m.needAck && m.seq == 4 && m.acks == 1, "four frames joined, acknowledge due, B4 next");
    float v[4]; bool h[4]; int n = tp20::parseBlock(m.data(), m.len(), 10, v, h);
    expect(n == 4 && fabs(v[0] - 1.128f) < 1e-4 && fabs(v[1] - 1.104f) < 1e-4 && fabs(v[2] - 1.116f) < 1e-4, "block 10: 1.128 / 1.104 / 1.116 / 1.104 A");
    const uint8_t b3[] = {0x61, 3, 0x17, 0x80, 0x4C, 0x17, 0x80, 0x74, 0x17, 0x80, 0x52, 0x17, 0x80, 0x76}; n = tp20::parseBlock(b3, 14, 3, v, h);
    expect(n == 4 && v[0] == 38 && v[1] == 58 && v[2] == 41 && v[3] == 59, "block 3: 38 / 58 / 41 / 59 %");
    const uint8_t b20[] = {0x61, 0x14, 8, 0x0A, 3, 0x25, 0, 0xC2, 8, 0x0A, 2}; n = tp20::parseBlock(b20, 11, 20, v, h);
    expect(n == 2 && fabs(v[0] - 3) < 1e-5 && !h[1], "block 20: mode 3, the empty slot left out");
    tp20::Rx g; g.feed("B1\r20001A610A180C5E\r220C5C2500002500\r"); expect(g.gap && !g.whole(), "a missing frame is noticed"); }
  printf("2. a good link (45 ms over Bluetooth, as the drive logs show)\n");
  setup0(); bool back = runDamperTest(); show();
  expect(back && !strcmp(dampMsg, "finished") && damp.drops == 0 && mod.badSeq == 0, "runs the full 4 minutes, no dropout, sequence numbers right");
  expect(!mod.sawFC, "the adapter's own flow control is off");
  expect(damp.have[0] == 15 && fabs(damp.v[0][0] - 1.128f) < 1e-3 && damp.have[1] == 15 && fabs(damp.v[2][0] - 3) < 1e-3 && damp.have[3], "currents, heights, mode and temperatures all in");
  expect(damp.part[0].engTries == 0 && damp.part[1].engOk > 50 && damp.part[1].engOk == damp.part[1].engTries && wentWrong.empty(), "the engine answers in between in the second half only");
  expect(val[F_RPM] == 1000 && val[F_KMH] == 40 && fabs(val[F_OIL] - 194) < 1 && fabs(val[F_CLT] - 181.4) < 1, "RPM, speed, oil and coolant decoded from raw frames");
  expect(!elm.raw && elm.caf && elm.cfc && elm.hdr == 0x7DF, "the adapter is back in its normal mode afterwards");
  expect(dampRows > 100 && !dampOn, "readings kept for the CSV");
  printf("3. less good links\n");
  setup0(); cfg.ble = 150; runDamperTest(); show(); expect(damp.opens > 0 && damp.part[0].reads > 50 && damp.drops == 0, "slow Bluetooth (150 ms): still reads, only slower");
  setup0(); cfg.spikeEvery = 97; cfg.spikeMs = 1300; runDamperTest(); show(); expect(!strcmp(dampMsg, "finished") && damp.drops > 0 && damp.opens > 1 && damp.part[0].reads > 100, "a hiccup now and then: reopens the channel, counts it, carries on");
  setup0(); cfg.countWorks = false; cfg.kwpMs = 25; runDamperTest(); show(); expect(strcmp(dampMsg, "finished") || damp.part[0].reads > 50, "an adapter that ignores the reply count: ends or reads, never hangs");
  setup0(); cfg.pending = true; runDamperTest(); show(); expect(damp.drops == 0, "\"wait\" (7F 21 78) then the answer: taken");
  printf("4. when it can't work\n");
  setup0(); cfg.knowsPB = false; back = runDamperTest(); expect(back && strstr(dampMsg, "ATPBC001") && !damp.opens, "an adapter without raw CAN mode: says so");
  setup0(); cfg.module = false; uint32_t t0 = fakeMs; back = runDamperTest(); expect(back && !damp.opens && strstr(dampMsg, "didn't answer") && fakeMs - t0 < 30000, "no damper module: says so within 30 s");
  setup0(); cfg.silentAfter = 40; runDamperTest(); show(); expect(damp.opens == 1 && strstr(dampMsg, "didn't answer") && !dampOn, "the module goes quiet for good: ends with why");
  printf("5. stopping\n");
  auto during = [&](int at, std::function<void()> f) { static int n; n = 0; fakeAdapter = [=](const std::string &c) { if (++n == at) f(); return adapter(c); }; };
  setup0(); during(200, [] { senderPsi = 8; }); runDamperTest(); expect(strstr(dampMsg, "on boost") && !elm.raw, "over 5 psi: ends, adapter back to normal");
  setup0(); during(200, [] { dampStop = true; }); runDamperTest(); expect(!strcmp(dampMsg, "stopped") && !elm.raw, "the Stop button");
  setup0(); during(200, [] { setReleased(true); }); back = runDamperTest(); expect(!back && strstr(dampMsg, "released") && !dampOn, "OBD released on the pod: ends");
  released = false;
  setup0(); during(200, [] { client->disconnect(); }); back = runDamperTest(); expect(!back && strstr(dampMsg, "disconnected") && !dampOn && damp.drops == 0, "the adapter drops off: ends, not counted as a protocol dropout");
  printf(fails ? "%d FAILED\n" : "all damper tests passed\n", fails);
  return fails != 0;
}
