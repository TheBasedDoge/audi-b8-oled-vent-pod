// Desktop test for firmware/S5GaugePod_Test/home_link.h: the whole trip home, in real time (about 2 minutes),
// against a real Samba server. Run by tools/share_test.sh.
#include "WiFi.h"
#include <fstream>
#include <sstream>
#include <sys/stat.h>
static struct { bool homeOn, autoUpd; char homeSsid[33], homePass[65], sharePath[128], shareUser[64], sharePass[64]; } S;
static bool fwTrial = false;
namespace logx {                                  // the logger, as far as the upload sees it
struct Ent { uint32_t k, size; bool sd, rec; };
static Ent ents[100]; static bool fsOk = true, open = false, sentClear = false;
enum { J_NONE, J_LIST, J_READ, J_SENT };
static std::mutex m; static std::map<uint32_t, std::string> files; static uint32_t recK = 0; static std::map<uint32_t, uint32_t> sent;
static bool wasSent(uint32_t k, uint32_t s) { return sent.count(k) && sent[k] == s; }
static int ask(uint8_t j, uint32_t k = 0, bool = false, uint32_t off = 0, uint8_t *b = nullptr, int n = 0) {
  std::lock_guard<std::mutex> l(m);
  if (j == J_LIST) { int c = 0; for (auto it = files.rbegin(); it != files.rend(); ++it) ents[c++] = {it->first, (uint32_t)it->second.size(), false, open && it->first == recK}; return c; }
  if (j == J_READ) { if (!files.count(k)) return -1; auto &f = files[k]; if (off >= f.size()) return 0; int g = std::min<size_t>(n, f.size() - off); memcpy(b, f.data() + off, g); return g; }
  sent[k] = n; return 0;
}
}
#include "home_link.h"

static int fails = 0;
static void expect(bool ok, const char *what) { printf("  %-74s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) { fails++; printf("       (state %d, \"%s\", firmware \"%s\")\n", home::st, home::msg, home::fwMsg); } }
static std::string dir;
static std::string slurp(const std::string &p) { std::ifstream f(dir + "/" + p, std::ios::binary); std::stringstream s; s << f.rdbuf(); return s.str(); }
static void spit(const std::string &p, const std::string &d) { std::ofstream f(dir + "/" + p, std::ios::binary); f << d; f.close(); chmod((dir + "/" + p).c_str(), 0666); }
static std::string log_(int seed, size_t n) { std::string s = "ms,psi,rpm\n"; unsigned x = seed * 7919 + 13; while (s.size() < n) { x = x * 1103515245 + 12345; char b[40]; snprintf(b, sizeof b, "%u,%d.%02d,%u\n", (unsigned)s.size(), (int)(x >> 16) % 20, (x >> 8) % 100, 700 + (x >> 12) % 6000); s += b; } s.resize(n); return s; }
static guard::Home car; static bool loopStuck = false; static std::vector<std::string> toasts;   // toasts: what the pod's screen said, in order
static bool fracBad = false, isFull = false;
// run the web task for up to secs, until done() says so
template <class F> static bool go(double secs, F done) {
  uint32_t t0 = millis(), last = 0;
  while (millis() - t0 < secs * 1000) {
    if (!loopStuck) { home::fwStep(); if (millis() - last >= 50) { last = millis(); home::step(car); } }
    { home::Screen s; std::string t = !home::screen(s, millis()) ? "-" : s.kind == home::K_DONE ? std::string(s.small) + " / " + s.big : s.kind == home::K_FAIL ? std::string(s.big) + " / " + s.note : std::string(s.big) + " " + s.small + " / " + s.note;
      isFull = t != "-" && s.full;
      if (toasts.empty() || toasts.back() != t) { toasts.push_back(t); if (getenv("VERBOSE")) printf("        [screen] %s\n", t.c_str()); }
      if (s.frac > 1 || (t != "-" && s.frac < -1)) fracBad = true; }
    if (done()) return true;
    vTaskDelay(1);
  }
  return false;
}
static std::string now_() { return toasts.back(); }
static bool never() { return false; }
static bool toasted(const char *t) { return std::find(toasts.begin(), toasts.end(), t) != toasts.end(); }
static void drive(float kmh) { car.speedFresh = true; car.obd = true; car.kmh = kmh; }
static void grow(int k, size_t n) { std::lock_guard<std::mutex> l(logx::m); std::string all = log_(k, logx::files[k].size() + n); logx::files[k] = all; }

int main(int ac, char **av) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  dir = av[2]; Serial.quiet = !getenv("VERBOSE");
  home::runVer = 10400; car.freeKB = 55;
  int r = system(("rm -rf '" + dir + "/Audi S5'/*").c_str()); (void)r;
  for (int k = 1; k <= 5; k++) logx::files[k] = log_(k, 200000 + k * 1000);
  S.autoUpd = true;

  printf("not set up\n");
  drive(0); go(0.5, never);
  expect(home::st == home::H_OFF && WiFi.scans == 0, "nothing happens");
  strcpy(S.homeSsid, "Home net"); strcpy(S.homePass, "house 1234"); snprintf(S.sharePath, sizeof(S.sharePath), "\\\\%s\\pod\\Audi S5", av[1]); strcpy(S.shareUser, "gauge"); strcpy(S.sharePass, "pw-123 x"); S.homeOn = true; home::changed = true;

  printf("driving, then arriving\n");
  logx::files[6] = log_(6, 900000); logx::recK = 6; logx::open = true;
  WiFi.there = false; drive(80); go(4, never);
  expect(WiFi.scans == 0, "80 km/h: doesn't look");
  drive(10); expect(go(5, [] { return WiFi.scans > 0; }), "slows down: looks"); go(0.5, never);
  expect(home::st == home::H_WAIT && WiFi.joins == 0, "not there: carries on");
  expect(!WiFi.badOrder && !WiFi.auto_, "modem sleep on before joining (Bluetooth), no reconnecting by itself");
  WiFi.there = true; drive(60); go(1, never); drive(8);
  expect(go(26, [] { return home::okAt != 0; }), "pulls in: joins and sends everything");
  bool all = true; for (int k = 1; k <= 6; k++) { char n[60]; snprintf(n, sizeof n, "Audi S5/logs/log_%04d.csv", k); if (slurp(n) != logx::files[k]) all = false; }
  expect(all, "all six are there, whole, the one being recorded too");
  go(0.1, never);
  expect(toasted("JOINING HOME WI-FI / KEEP THE KEY ON") && toasted("SENDING LOG 1 OF 6 / KEEP THE KEY ON") && toasted("SENDING LOG 6 OF 6 / KEEP THE KEY ON"), "the screen says so all along: keep the key on");
  expect(now_() == "LOGS SENT / OK TO TURN OFF", "...and then that it's OK to turn off");
  expect(!isFull, "still rolling: a ring and a capsule, not the whole screen"); drive(0); go(0.2, never); expect(isFull, "parked: the whole screen"); car.speedFresh = false; go(0.3, never); expect(isFull, "a missing speed reading doesn't flip it"); drive(0);
  go(11, never); expect(now_() == "LOGS SENT / OK TO TURN OFF", "which stays up after a drive, while the current log is topped up");
  expect(logx::sent.size() == 5 && home::waiting == 0, "the finished ones are remembered, the current one isn't");
  expect(home::fwDone && !strcmp(home::fwMsg, "Up to date"), "no firmware there: up to date");
  grow(6, 50000); go(7, never);
  expect(slurp("Audi S5/logs/log_0006.csv") == logx::files[6], "the current log is topped up");
  int j = WiFi.joins; go(3, never); expect(home::st == home::H_ON && WiFi.joins == j, "stays on while parked with the engine running");

  printf("the engine stops\n");
  grow(6, 5000); logx::open = false;
  expect(go(8, [] { return logx::sent.count(6) == 1; }) && slurp("Audi S5/logs/log_0006.csv") == logx::files[6], "the finished log goes out whole");
  expect(go(30, [] { return home::st == home::H_WAIT; }) && !WiFi.joined, "nothing left: lets go of the network");
  j = WiFi.scans; go(1, never);

  printf("new firmware on the share\n");
  int mk = system(("mkdir -p '" + dir + "/Audi S5/firmware/release'; chmod -R 777 '" + dir + "/Audi S5'").c_str()); (void)mk;
  std::string fw = log_(99, 1900000); const uint8_t hd[4] = {0x32, 0x54, 0xCD, 0xAB}; fw[0] = (char)0xE9; memcpy(&fw[32], hd, 4);
  spit("Audi S5/firmware/release/S5GaugePod_v1.4.1.bin", fw); spit("Audi S5/firmware/release/S5GaugePod_v1.3.6.bin", fw);
  logx::files[7] = log_(7, 300000); logx::recK = 7; logx::open = true; home::fwDone = false;
  drive(8); fwTrial = true; home::askNow = true;
  expect(go(20, [] { return home::okAt && home::st == home::H_ON && slurp("Audi S5/logs/log_0007.csv").size() == 300000; }) && Update.begins == 0, "this build is still on trial: not fetched yet");
  fwTrial = false; go(7, never);
  expect(Update.begins == 0 && strstr(home::fwMsg, "once parked") && now_() == "UPDATE 1.4.1 FOUND / PARK TO GET IT", "still rolling: waits, and says so");
  drive(0); go(12, [] { return Update.begins == 1 && Update.got.size() > 300000; });
  drive(12); go(2, never);
  expect(!Update.run && Update.ends == 0 && !home::readyVer && home::st == home::H_ON, "drives on in the middle: called off, nothing changes");
  drive(0); go(12, [] { return Update.begins == 2; }); go(0.1, never); expect(isFull, "parked again: the whole screen");
  home::tapped(); go(0.1, never); expect(now_() == "DOWNLOADING UPDATE 1.4.1 / KEEP THE KEY ON" && !isFull, "tapped: shrinks to the ring and capsule, and carries on");
  expect(go(12, [] { return home::readyVer == 10401; }) && Update.got == fw && Update.ends == 1, "parked: fetched whole and checked");
  expect(prefs.getUInt("upver", 0) == 10401 && toasted("DOWNLOADING UPDATE 1.4.1 / KEEP THE KEY ON"), "ready for the next start");
  go(1, never); expect(now_() == "UPDATE 1.4.1 READY / OK TO TURN OFF", "the screen: update ready, OK to turn off");
  home::tapped(); go(6, never); expect(now_() == "-", "tapped away: stays away");
  go(7, never); expect(Update.begins == 2, "not fetched again");
  spit("Audi S5/firmware/S5GaugePod_v1.4.2.bin", log_(5, 1500000)); home::fwDone = false;
  go(12, [] { return (bool)home::fwDone; });
  expect(strstr(home::fwMsg, "isn't the app firmware") && home::readyVer == 10401 && !bootSetBack, "one that isn't firmware: refused, 1.4.1 still ready");
  go(1, never); expect(now_() == "UPDATE 1.4.1 READY / OK TO TURN OFF" || now_() == "-", "...and the screen doesn't call the refused one ready");
  spit("Audi S5/firmware/S5GaugePod_v1.4.2.bin", fw); home::fwDone = false; Update.corrupt = true;
  go(14, [] { return (bool)home::fwDone; });
  expect(strstr(home::fwMsg, "check out") && !home::readyVer && bootSetBack == 1 && prefs.getUInt("upver", 0) == 0, "a damaged one: refused, and the next start is this build again");
  Update.corrupt = false; home::badVer = 10402; home::fwDone = false;
  expect(go(12, [] { return home::readyVer == 10401; }), "1.4.2 marked bad: 1.4.1 instead");
  home::readyVer = 0; home::badVer = 0; home::fwDone = false; loopStuck = false;
  go(12, [] { return Update.run && Update.got.size() > 200000; }); home::fwYield(); Update.run = true; int ab = Update.aborts;   // the phone starts one itself
  car.busy = true; go(12, [] { return !home::working && home::st != home::H_ON; });
  expect(Update.aborts == ab && Update.run && !home::readyVer, "the phone installs one itself: the fetch gets out of its way");
  Update.run = false; car.busy = false; home::fwDone = true;

  printf("starts after an update\n");
  { auto P = [](const char *k) { return prefs.getUInt(k, 0); };
    prefs.v.clear(); prefs.v["upver"] = 10401;
    expect(home::startCheck(10401) && !P("upver") && !home::badVer, "it's running: says so once"); expect(!home::startCheck(10401), "...and not again");
    int fetches = 0; prefs.v.clear();                        // 1.4.1 always crashes, and the pod goes back to 1.4.0
    for (int boot = 0; boot < 8; boot++) { home::startCheck(10400); if (home::badVer != 10401) { home::unready(); prefs.putUInt("upver", 10401); fetches++; } }
    expect(fetches == 2 && home::badVer == 10401, "one that never starts: fetched twice, then left alone");
    prefs.v["upver"] = 10402; expect(home::startCheck(10402), "the next version still goes in");
    prefs.v.clear(); home::startCheck(10400); }

  printf("driving off\n");
  home::askNow = true; go(25, [] { return home::st == home::H_ON && home::working; });
  drive(45); expect(go(3, [] { return !WiFi.joined; }) && now_() == "-", "over 40 km/h: lets go, nothing on the screen");
  drive(0); home::askNow = true; go(8, [] { return home::st == home::H_ON; }); go(1, never);
  WiFi.there = false; go(12, [] { return home::st == home::H_WAIT; });
  expect(home::st == home::H_WAIT && !home::working && now_() != "LOST THE SHARE / SEE THE PHONE PAGE" && !home::phaseBusy(), "out of range: back to waiting, no fault shown");

  printf("wrong settings\n");
  WiFi.there = true; strcpy(S.homePass, "wrong one"); home::changed = home::askNow = true;
  go(20, [] { return strstr(home::msg, "password") != nullptr; }); expect(strstr(home::msg, "Couldn't join") && home::msgBad && now_() == "HOME WI-FI FAILED / SEE THE PHONE PAGE", "Wi-Fi password: says so, on the screen too");
  strcpy(S.homePass, "house 1234"); strcpy(S.sharePass, "nope"); home::changed = home::askNow = true;
  go(10, [] { return strstr(home::msg, "refused") != nullptr; }); expect(strstr(home::msg, "refused that user") && now_() == "SHARE NOT REACHED / SEE THE PHONE PAGE", "share password: says so, on the screen too");
  toasts.clear(); home::askNow = false; go(16, never); expect(now_() == "-", "...for 15 s");
  toasts.clear(); go(50, [] { return (home::st == home::H_LEAVE); }); go(1, never); expect(!toasted("JOINING HOME WI-FI / KEEP THE KEY ON") && now_() == "-", "tried again by itself: not on the screen a second time");
  strcpy(S.sharePass, "pw-123 x"); WiFi.sub = 4; home::changed = home::askNow = true;
  go(10, [] { return strstr(home::msg, "192.168.4") != nullptr; }); expect(strstr(home::msg, "192.168.4"), "a home network on the pod's own addresses: says so");
  WiFi.sub = 1; WiFi.there = false; home::changed = home::askNow = true;
  go(5, [] { return strstr(home::msg, "Didn't find") != nullptr; }); expect(strstr(home::msg, "Didn't find"), "not there when asked: says so");
  expect(now_() == "WI-FI NOT FOUND / SEE THE PHONE PAGE", "...on the screen too");
  WiFi.there = true; home::okAt = 0; toasts.clear(); home::tryNow();      // the pod's SYNC NOW
  expect(go(15, [] { return home::okAt != 0; }), "put right: works again");
  expect(toasted("LOOKING FOR WI-FI / KEEP THE KEY ON") && toasted("JOINING HOME WI-FI / KEEP THE KEY ON"), "SYNC NOW: the screen follows from the tap");
  go(8, [] { return !home::phaseBusy(); }); home::okAt = 0; grow(7, 40000); int j2 = WiFi.joins; home::tryNow(); home::tryNow();
  expect(go(20, [] { return home::okAt != 0; }) && WiFi.joins == j2 + 1 && slurp("Audi S5/logs/log_0007.csv") == logx::files[7], "SYNC NOW while already connected: starts over and sends it all, once");
  go(1, never); car.busy = true; home::tryNow(); toasts.clear(); go(44, [] { return home::ph == home::PH_FAIL; }); go(0.1, never);
  expect(now_() == "CAN'T SYNC JUST NOW / SEE THE PHONE PAGE" && !home::askNow, "SYNC NOW during a scan: gives up after 40 s and says so"); car.busy = false;
  expect(!fracBad, "the progress bar stayed in range");
  S.homeOn = false; home::changed = true; expect(go(12, [] { return home::st == home::H_OFF; }) && !WiFi.joined, "switched off: stops");
  printf(fails ? "%d FAILED\n" : "all home Wi-Fi tests passed\n", fails);
  fflush(stdout); _Exit(fails != 0);
}
