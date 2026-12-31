// Runs firmware/S5GaugePod_Test/share_sync.h (and the copy of libsmb2 the pod uses) against a real Samba server.
// build and run: sh tools/share_test.sh   (needs samba; it starts its own on a high port, in a temporary folder)
#include <cstdio>
#include <cstdlib>
#include <string>
#include <fstream>
#include <sstream>
#include <functional>
#include <chrono>
#include <sys/stat.h>
#include "share_sync.h"
using namespace share;
static int fails = 0;
static const char *lastErr = "";
static void expect(bool ok, const char *what) { printf("  %-72s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) { fails++; if (*lastErr) printf("       last message: %s\n", lastErr); } }
static std::string root;
static std::string slurp(const std::string &p) { std::ifstream f(root + p, std::ios::binary); std::stringstream s; s << f.rdbuf(); return s.str(); }
static void put(const std::string &p, const std::string &d) { std::ofstream f(root + p, std::ios::binary); f << d; }
static bool there(const std::string &p) { struct stat st; return stat((root + p).c_str(), &st) == 0; }
static std::string log_(int seed, size_t n) { std::string s = "ms,psi,rpm\n"; unsigned x = seed; while (s.size() < n) { x = x * 1103515245 + 12345; s += std::to_string(x % 100000) + ",1.0," + std::to_string(x % 7000) + "\n"; } s.resize(n); return s; }
struct Mem { std::string d; int reads = 0, failAt = -1; };
static int rd(void *c, uint32_t off, uint8_t *b, int n) { Mem &m = *(Mem *)c; if (m.failAt >= 0 && m.reads++ >= m.failAt) return 0; if (off + n > m.d.size()) n = (int)m.d.size() - (int)off; if (n > 0) memcpy(b, m.d.data() + off, n); return n; }
static int budget = -1;
static bool stopper() { return budget >= 0 && budget-- == 0; }
int main(int ac, char **av) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  std::string host = av[1]; root = av[2]; root += "/";
  static uint8_t buf[65536]; volatile uint32_t sent = 0;
  printf("paths, names and versions\n");
  { Cfg c{}; expect(parsePath("\\\\192.168.0.10\\pod", c) && !strcmp(c.host, "192.168.0.10") && !strcmp(c.name, "pod") && !c.dir[0], "\\\\server\\share");
    expect(parsePath(" //nas/media/Cars/S5 Pod/ ", c) && !strcmp(c.dir, "Cars/S5 Pod"), "//server/share/folder with a space");
    expect(parsePath("smb://nas/pod", c) && !strcmp(c.name, "pod"), "smb://server/share");
    expect(!parsePath("nas", c) && !parsePath("", c) && !parsePath("\\\\nas", c) && !parsePath("\\\\nas\\", c) && !parsePath("\\\\\\", c), "no share in it: refused");
    parseUser("WORK\\gauge", c); expect(!strcmp(c.domain, "WORK") && !strcmp(c.user, "gauge"), "DOMAIN\\user"); parseUser("gauge", c); expect(!c.domain[0] && !strcmp(c.user, "gauge"), "just a user");
    expect(versionOfFile("S5GaugePod_v1.4.0.bin") == 10400 && versionOfFile("S5GaugePod_v1.1.bin") == 10100 && versionOfFile("S5GaugePod_v1.10.2.bin") == 11002, "release names");
    expect(!versionOfFile("S5GaugePod_v1.0.elf") && !versionOfFile("S5GaugePod_v1.4.0.bin.part") && !versionOfFile("S5GaugePod_v1.4.0 (1).bin") && !versionOfFile("other_v9.9.9.bin") && !versionOfFile("S5GaugePod_v1.4.0-beta.bin"), "anything else isn't one"); }
  Cfg g{}; parsePath(("//" + host + "/pod/Audi S5").c_str(), g); parseUser("gauge", g); strcpy(g.pass, "pw-123 x");
  printf("connecting\n");
  { Client k; Cfg b = g; strcpy(b.pass, "wrong"); expect(!k.connect(b) && strstr(k.err, "refused"), "wrong password: says so"); if (fails) printf("     \"%s\"\n", k.err);
    b = g; strcpy(b.name, "nope"); expect(!k.connect(b) && strstr(k.err, "no share"), "no such share: says so"); if (fails) printf("     \"%s\"\n", k.err);
    b = g; snprintf(b.host, sizeof b.host, "127.0.0.1:1"); expect(!k.connect(b) && strstr(k.err, "reach"), "nothing there: says so"); if (fails) printf("     \"%s\"\n", k.err); }
  static Client k; lastErr = k.err; bool up = k.connect(g); expect(up, "right name and password"); if (!up) { printf("     \"%s\"\n", k.err); return 1; }
  printf("sending logs\n");
  const char *D = "Audi S5/logs";
  expect(k.makeDirs(D) && there("Audi S5/logs") && k.makeDirs(D), "the folder is made, and once is enough");
  Mem m{log_(1, 3000000)};
  auto t0 = std::chrono::steady_clock::now();
  expect(pushFile(k, D, "log_0001.csv", m.d.size(), rd, &m, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0001.csv") == m.d && sent == m.d.size(), "a 3 MB log arrives whole");
  printf("     (%.0f ms)\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
  sent = 0; expect(pushFile(k, D, "log_0001.csv", m.d.size(), rd, &m, buf, sizeof buf, stopper, &sent) == SAME && sent == 0, "again: nothing to send");
  Mem n{log_(2, 1000000)}; budget = 5;
  expect(pushFile(k, D, "log_0002.csv", n.d.size(), rd, &n, buf, sizeof buf, stopper, &sent) == STOPPED && slurp("Audi S5/logs/log_0002.csv") == n.d.substr(0, 5 * 65536), "driving off in the middle: stops, keeps what's there");
  budget = -1; sent = 0; expect(pushFile(k, D, "log_0002.csv", n.d.size(), rd, &n, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0002.csv") == n.d && sent == n.d.size() - 5 * 65536, "next time: only the rest");
  { std::string full = log_(3, 400000); Mem live{full.substr(0, 100000)}; bool ok = true;
    for (size_t z = 100000; z <= 400000; z += 25000) { live.d = full.substr(0, z); ok = ok && pushFile(k, D, "log_0003.csv", z, rd, &live, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0003.csv") == live.d; }
    expect(ok, "the log being recorded, topped up 13 times"); }
  { Mem o{log_(9, 3500000)}; expect(pushFile(k, D, "log_0001.csv", o.d.size(), rd, &o, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0001_2.csv") == o.d && slurp("Audi S5/logs/log_0001.csv") == m.d, "same number, another (longer) drive: its own name");
    Mem s{log_(8, 5000)}; expect(pushFile(k, D, "log_0001.csv", s.d.size(), rd, &s, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0001_3.csv") == s.d && slurp("Audi S5/logs/log_0001.csv") == m.d, "...a shorter one too");
    expect(pushFile(k, D, "log_0001.csv", o.d.size(), rd, &o, buf, sizeof buf, stopper, &sent) == SAME, "...and it's found again next time"); }
  { Mem h{log_(4, 11)}; expect(pushFile(k, D, "log_0004.csv", 11, rd, &h, buf, sizeof buf, stopper, &sent) == SENT && slurp("Audi S5/logs/log_0004.csv") == h.d, "a drive of only the header line"); }
  { Mem bad{log_(5, 500000)}; bad.failAt = 3; expect(pushFile(k, D, "log_0005.csv", 500000, rd, &bad, buf, sizeof buf, stopper, &sent) == FAILED && !k.lost && strstr(k.err, "read the log"), "the pod's storage fails to read: says so, stays connected"); }
  { chmod((root + "Audi S5/logs/log_0002.csv").c_str(), 0444); Mem x{n.d + "more\n"}; expect(pushFile(k, D, "log_0002.csv", x.d.size(), rd, &x, buf, sizeof buf, stopper, &sent) == FAILED && strstr(k.err, "allowed"), "not allowed to write: says so"); if (fails) printf("     \"%s\"\n", k.err); }
  printf("firmware\n");
  { Fw f; expect(!newestFw(k, "Audi S5", 10306, 0, f), "no firmware folder: nothing");
    mkdir((root + "Audi S5/firmware").c_str(), 0777); mkdir((root + "Audi S5/firmware/release").c_str(), 0777);
    std::string img(1994880, 'x'); for (size_t i = 0; i < img.size(); i++) img[i] = (char)(i * 31 + i / 777); img[0] = (char)0xE9;
    put("Audi S5/firmware/release/S5GaugePod_v1.3.6.bin", img); put("Audi S5/firmware/release/S5GaugePod_v1.0.elf", img); expect(!newestFw(k, "Audi S5", 10306, 0, f), "only the version it has: nothing");
    put("Audi S5/firmware/release/S5GaugePod_v1.4.0.bin", img); put("Audi S5/firmware/S5GaugePod_v1.3.9.bin", img); put("Audi S5/firmware/S5GaugePod_v1.5.0.bin", img.substr(0, 300000));
    expect(newestFw(k, "Audi S5", 10306, 0, f) && f.v == 10400 && f.size == img.size() && !strcmp(f.ver, "1.4.0"), "the newest, wherever it is; a half-copied one is left alone");
    Fw o; expect(newestFw(k, "Audi S5", 10306, 10400, o) && o.v == 10309, "one that didn't start before is skipped"); expect(!newestFw(k, "Audi S5", 10400, 0, o), "never an older one");
    std::string got; auto sink = [](void *c, const uint8_t *b, int n, uint32_t, uint32_t) { ((std::string *)c)->append((const char *)b, n); return true; };
    expect(pullFile(k, f.path, f.size, buf, 32768, sink, &got, stopper) && got == img, "it arrives whole");
    got.clear(); budget = 10; expect(!pullFile(k, f.path, f.size, buf, 32768, sink, &got, stopper) && got.size() == 10 * 32768 && !k.lost, "driving off in the middle: stops"); budget = -1; }
  printf("out of range: the server goes silent, nothing closes\n");
  { auto timed = [&](const char *what, std::function<void()> f) { auto a = std::chrono::steady_clock::now(); f(); double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count(); char t[120]; snprintf(t, sizeof t, "%s (%.1f s)", what, s); expect(s < 15, t); };
    Mem x{log_(7, 3000000)}; static int at; at = 6; auto freeze = []() { if (at-- == 0) { int r = system("pkill -STOP smbd"); (void)r; } return false; };
    Res r = SAME; timed("in the middle of a log: gives up", [&] { r = pushFile(k, D, "log_0007.csv", x.d.size(), rd, &x, buf, sizeof buf, freeze, &sent); }); expect(r == FAILED && k.lost, "...and says it failed");
    timed("closing then", [&] { k.close(); });
    timed("connecting to a silent server", [&] { expect(!k.connect(g), "doesn't connect"); });
    { int r2 = system("pkill -CONT smbd; sleep 0.3"); (void)r2; }
    expect(k.connect(g), "back in range: connects again"); at = -1; expect(pushFile(k, D, "log_0007.csv", x.d.size(), rd, &x, buf, sizeof buf, freeze, &sent) == SENT && slurp("Audi S5/logs/log_0007.csv") == x.d, "...and finishes the log");
    { int r2 = system("pkill -STOP smbd"); (void)r2; } timed("closing a connection that went silent", [&] { k.close(); }); { int r2 = system("pkill -CONT smbd; sleep 0.3"); (void)r2; }
    expect(k.connect(g), "connects again"); }
  printf("the server going away\n");
  { Mem x{log_(6, 3000000)}; static int killAt; killAt = 6; auto killer = []() { if (killAt-- == 0) { int r = system("pkill -9 smbd"); (void)r; } return false; };
    auto a = std::chrono::steady_clock::now(); Res r = pushFile(k, D, "log_0006.csv", x.d.size(), rd, &x, buf, sizeof buf, killer, &sent);
    double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
    expect(r == FAILED && k.lost && s < 20, "cut off in the middle: gives up"); printf("     (after %.1f s: \"%s\")\n", s, k.err);
    std::string part = slurp("Audi S5/logs/log_0006.csv"); expect(part.size() < x.d.size() && x.d.compare(0, part.size(), part) == 0, "what's there is the start of the log"); k.close(); expect(!k.c, "closing afterwards is safe"); }
  printf(fails ? "%d FAILED\n" : "all shared folder tests passed\n", fails); return fails != 0;
}
