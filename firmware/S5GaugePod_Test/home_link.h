// =====================================================================
//  S5 Gauge Pod - home Wi-Fi: logs go out to a shared folder, firmware comes in from it
//
//  When the car is parked or rolling slowly the pod looks for the home network, joins it next to its
//  own (which stays up), and then, over SMB (share_sync.h):
//    1. sends the newest log, 2. looks for newer firmware, 3. sends every other log that isn't there yet,
//    4. keeps the log being recorded topped up every 5 s, because the pod loses power with the key.
//  Whatever a drive left unsent goes the next time the car starts at home.
//
//  Who does what:
//    step()    in the web server's task: looking, joining, leaving, and writing firmware to the flash
//    worker()  its own task: the network side. Its stack is in PSRAM (internal RAM is short with Wi-Fi and
//              Bluetooth both up), so it must never touch the flash: logs are read by the log task
//              (logx::ask) and firmware is written by step().
//  The radio has one channel: joining moves the pod's own network to the home router's channel, which
//  drops a phone for a moment. So it waits while the pod's page is in use, unless asked ("Try it now").
//  The pod's web page is not offered on the home network (the server listens on the pod's own address only).
// =====================================================================
#pragma once
#include <WiFi.h>
#include <Update.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include "share_sync.h"
#include "guards.h"

namespace home {

enum St : uint8_t { H_OFF, H_WAIT, H_LOOK, H_JOIN, H_ON, H_LEAVE };
static volatile uint8_t st = H_OFF;
static volatile bool askNow = false, changed = false;        // from the page: "Try it now", new settings
static uint32_t runVer = 0;                                  // this firmware, 1.4.0 = 10400
static volatile uint32_t badVer = 0;                         // a version that was tried and didn't take

// what the page shows
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static char msg[120] = "", fwMsg[80] = "", nowName[24] = "";
static bool msgBad = false;
static volatile uint32_t sent = 0, nowSize = 0, nowDone = 0, okAt = 0;
static volatile int  waiting = -1, sentLogs = 0, fwPct = -1;
static volatile uint32_t readyVer = 0;                       // fetched, starts at the next key-on
static void say(const char *m, bool bad = false) {
  portENTER_CRITICAL(&mux); bool same = !strcmp(msg, m); snprintf(msg, sizeof(msg), "%s", m); msgBad = bad; portEXIT_CRITICAL(&mux);
  if (!same) Serial.printf("[home] %s\n", m);
}
static void sayFw(const char *m) {
  portENTER_CRITICAL(&mux); snprintf(fwMsg, sizeof(fwMsg), "%.79s", m); portEXIT_CRITICAL(&mux);
  Serial.printf("[home] firmware: %s\n", m);
}

// What the pod's own screen says (screen() below): one pill from joining until it's safe to turn the car off.
enum Ph : uint8_t { PH_NONE, PH_LOOK, PH_JOIN, PH_LOGS, PH_FWWAIT, PH_FW, PH_CHECK, PH_DONE, PH_FAIL };
static volatile uint8_t  ph = PH_NONE;
static volatile uint32_t phAt = 0;
static volatile int      logI = 0, logN = 0;                 // sending log I of N
static volatile uint32_t allPast = 0, allSize = 0;           // bytes: the logs before this one, all of them
static const char *volatile failText = "";
static char phVer[12] = "";                                  // the version being fetched
static volatile bool arrived = false;                        // driven here, not started here: "OK TO TURN OFF" stays up
static volatile bool driving = false;                        // over 25 km/h: nothing to say
static volatile bool isSetUp = false;                        // switched on and filled in
static volatile bool failShown = false;                      // said once it didn't work: later tries keep quiet
static void phase(uint8_t p) { if (ph != p) { phAt = millis(); ph = p; } }
static bool phaseBusy() { return ph >= PH_LOOK && ph <= PH_CHECK; }

// ---------------------------------------------------------------- the worker (PSRAM stack: no flash, no Preferences)
static const int BUF = 32768, STACK = 20480;
static uint8_t *buf = nullptr;
static TaskHandle_t hWorker = nullptr;
static volatile bool working = false, stopReq = false, parkedNow = false, fwDone = false, workLeft = true, lastFailed = false;
static share::Cfg *cfg = nullptr;                            // copied by step() before each run
static volatile bool wantFw = false;
static share::Client link;
static bool stopping() { return stopReq; }
static bool fwStopping() { return stopReq || !parkedNow; }
static void phaseFail(const char *m) {
  if (working && stopReq) return;                            // driving off, not a fault
  failText = m; phase(failShown ? PH_NONE : PH_FAIL); failShown = true;
}

// a piece of firmware for step() to write: handed over through fwCmd
enum { FW_NONE, FW_WRITE, FW_END, FW_ABORT };
static volatile uint8_t fwCmd = FW_NONE;
static volatile bool fwOk = false, fwOpen = false;
static const uint8_t *fwB; static int fwN; static uint32_t fwOff, fwTotal, fwVer;
static bool fwAsk(uint8_t c) {
  fwCmd = c;
  for (int i = 0; i < 6000 && fwCmd != FW_NONE; i++) vTaskDelay(pdMS_TO_TICKS(5));   // 30 s: the final check reads it all back
  if (fwCmd != FW_NONE) { fwCmd = FW_NONE; return false; }   // the web task is tied up (a phone upload): call it off
  return fwOk;
}
static bool fwSink(void *, const uint8_t *b, int n, uint32_t off, uint32_t total) { fwB = b; fwN = n; fwOff = off; fwTotal = total; return fwAsk(FW_WRITE); }

struct Src { uint32_t k; bool sd; };
static int readLog(void *c, uint32_t off, uint8_t *b, int n) { Src *s = (Src *)c; int r = logx::ask(logx::J_READ, s->k, s->sd, off, b, n); if (r > 0) nowDone = off + r; return r; }

// Firmware on the share that's newer than this. False = the connection is gone.
static bool checkFirmware() {
  if (fwTrial) return true;                      // this build is still proving itself, and may need the other slot to go back to
  static share::Fw f;
  uint32_t have = runVer > readyVer ? runVer : (uint32_t)readyVer;
  if (!share::newestFw(link, cfg->dir, have, badVer, f)) {
    if (link.lost) return false;
    fwDone = true;
    if (!readyVer) sayFw(badVer > runVer ? "The newest one there didn't start on the pod, so it's skipped" : "Up to date");
    return true;
  }
  char m[200];
  if (fwStopping()) {
    snprintf(m, sizeof(m), "%s is there: fetched once parked", f.ver); sayFw(m);
    snprintf(phVer, sizeof(phVer), "%.11s", f.ver); if (!stopReq) phase(PH_FWWAIT);
    return true;
  }
  snprintf(m, sizeof(m), "Fetching %s", f.ver); sayFw(m);
  fwVer = f.v; fwPct = 0;
  snprintf(phVer, sizeof(phVer), "%.11s", f.ver); phase(PH_FW);
  bool ok = share::pullFile(link, f.path, f.size, buf, BUF, fwSink, nullptr, fwStopping);
  if (ok) { phase(PH_CHECK); ok = fwAsk(FW_END); } else if (fwOpen) fwAsk(FW_ABORT);
  fwPct = -1;
  if (ok) {
    fwDone = true; readyVer = f.v;
    snprintf(m, sizeof(m), "%s is ready: it starts at the next key-on", f.ver); sayFw(m);
  } else if (stopReq || !parkedNow) { sayFw("Interrupted: it starts over next time"); if (!stopReq) phase(PH_FWWAIT); }
  else { snprintf(m, sizeof(m), "Couldn't fetch %s%s%s", f.ver, link.err[0] ? ": " : "", link.err); sayFw(m); fwDone = !link.lost; }
  return !link.lost;
}

static void run() {
  lastFailed = true;
  say("Joined. Opening the share");
  if (!link.connect(*cfg)) { say(link.err, true); phaseFail("SHARE NOT REACHED"); return; }
  static char dir[120]; snprintf(dir, sizeof(dir), "%s%slogs", cfg->dir, cfg->dir[0] ? "/" : "");
  if (!link.makeDirs(dir)) { say(link.err[0] ? link.err : "Couldn't make the logs folder there", true); phaseFail("CAN'T WRITE TO SHARE"); return; }
  lastFailed = false;
  bool caughtUp = false; uint32_t quietSince = 0;
  while (!stopReq) {
    int n = logx::fsOk ? logx::ask(logx::J_LIST) : 0;
    if (n < 0) { say("The pod's storage isn't answering", true); lastFailed = true; phaseFail("LOGS NOT SENT"); return; }
    int todo = 0, i1 = 0; bool rec = false; uint32_t bytes = 0;
    for (int i = 0; i < n; i++) {
      const logx::Ent &e = logx::ents[i];
      rec |= e.rec;
      if (!e.rec && logx::wasSent(e.k, e.size)) continue;
      bytes += e.size; if (!e.rec) todo++;
    }
    waiting = todo;
    allPast = 0; allSize = bytes; logN = todo + (rec ? 1 : 0);
    bool bad = false, first = true;
    for (int i = 0; i < n && !stopReq; i++) {
      const logx::Ent e = logx::ents[i];
      if (e.rec ? !e.size : logx::wasSent(e.k, e.size)) continue;
      Src s = {e.k, e.sd};
      char name[24]; snprintf(name, sizeof(name), "log_%04lu.csv", (unsigned long)e.k);
      nowDone = 0; nowSize = e.size; logI = ++i1;
      if (!caughtUp) phase(PH_LOGS);
      portENTER_CRITICAL(&mux); strcpy(nowName, name); portEXIT_CRITICAL(&mux);
      if (!e.rec) { char m[60]; snprintf(m, sizeof(m), "Sending %s", name); say(m); }
      share::Res r = share::pushFile(link, dir, name, e.size, readLog, &s, buf, BUF, stopping, &sent);
      portENTER_CRITICAL(&mux); nowName[0] = 0; portEXIT_CRITICAL(&mux);
      if (link.lost) { say(link.err, true); lastFailed = true; phaseFail("LOST THE SHARE"); return; }
      allPast = allPast + e.size; nowDone = 0;
      if (r == share::FAILED) { say(link.err, true); bad = true; }        // that one log: the others may still go
      if (r == share::SENT && !e.rec) sentLogs = sentLogs + 1;
      if (!e.rec && (r == share::SENT || r == share::SAME)) { logx::ask(logx::J_SENT, e.k, e.sd, 0, nullptr, (int)e.size); waiting = --todo; }
      if (first && wantFw && !fwDone) { if (!checkFirmware()) { say("Lost the share", true); lastFailed = true; phaseFail("LOST THE SHARE"); return; } }
      first = false;
    }
    if (stopReq) break;
    if (wantFw && !fwDone && !checkFirmware()) { say("Lost the share", true); lastFailed = true; phaseFail("LOST THE SHARE"); return; }
    if (stopReq) break;
    if (!bad) {
      okAt = millis() | 1;
      say(rec ? "Every log is there. This drive's is kept up to date until the key is off" : "Every log is there");
      caughtUp = true;
      // nothing left that needs the key on (an update that waits for the car to be parked still does)
      if (phaseBusy() && !(ph == PH_FWWAIT && !fwDone)) { phase(PH_DONE); failShown = false; }
    } else if (phaseBusy()) phaseFail("SOME LOGS NOT SENT");
    if (rec) quietSince = 0;
    else if (!quietSince) quietSince = millis() | 1;
    else if (millis() - quietSince > 20000) { workLeft = bad; break; }    // nothing recording, nothing left: let go of the network
    for (int i = 0; i < 50 && !stopReq; i++) vTaskDelay(pdMS_TO_TICKS(100));
  }
}
static void worker(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    run();
    link.close();
    working = false;
  }
}
static bool startWorker() {
  if (!hWorker) {
    static StaticTask_t tcb;                               // the control block has to be internal
    StackType_t *stack = (StackType_t *)ps_malloc(STACK);
    if (!buf) buf = (uint8_t *)ps_malloc(BUF);
    if (!stack || !buf) return false;
    hWorker = xTaskCreateStaticPinnedToCore(worker, "home", STACK, nullptr, 1, stack, &tcb, 0);
    if (!hWorker) return false;
  }
  stopReq = false; working = true;
  xTaskNotifyGive(hWorker);
  return true;
}

// ---------------------------------------------------------------- the web task's side
// The other slot is about to be written over: if a fetched update is waiting there, start from this build again
static void unready() {
  if (readyVer) esp_ota_set_boot_partition(esp_ota_get_running_partition());
  readyVer = 0;
  prefs.remove("upver");
}
// At start-up: did the update that was fetched take? True when it's what's running now. One that didn't is
// fetched once more ("uptryv" remembers which), and after that never again ("upbad").
static bool startCheck(uint32_t running) {
  runVer = running;
  const uint32_t want = prefs.getUInt("upver", 0);
  const guard::Fetched f = guard::fetched(want, running, want && prefs.getUInt("uptryv", 0) == want ? 1 : 0);
  if (f != guard::FETCH_NONE) prefs.remove("upver");
  if (f == guard::FETCH_AGAIN) prefs.putUInt("uptryv", want);
  if (f == guard::FETCH_BAD) prefs.putUInt("upbad", want);
  badVer = prefs.getUInt("upbad", 0);
  return f == guard::FETCH_DONE;
}
static void fwStep() {                                       // write what the worker fetched
  uint8_t c = fwCmd;
  if (c == FW_NONE) return;
  bool ok = false;
  if (c == FW_WRITE) {
    if (fwOff == 0) {
      const uint8_t *b = fwB;                                // an app image for the ESP32, as for an upload from the phone
      bool app = fwN >= 36 && b[0] == 0xE9 && b[32] == 0x32 && b[33] == 0x54 && b[34] == 0xCD && b[35] == 0xAB;
      if (app) unready();
      if (!app) snprintf(link.err, sizeof(link.err), "that isn't the app firmware");
      else if (!Update.begin(fwTotal, U_FLASH)) snprintf(link.err, sizeof(link.err), "%s", Update.errorString());
      else fwOpen = true;
    }
    ok = fwOpen && Update.write((uint8_t *)fwB, fwN) == (size_t)fwN;
    if (fwOpen && !ok) { snprintf(link.err, sizeof(link.err), "%s", Update.errorString()); Update.abort(); fwOpen = false; }
    if (ok) fwPct = (int)((uint64_t)(fwOff + fwN) * 100 / fwTotal);
  } else if (c == FW_END) {
    // checks the whole image against its own checksum, then points the next start at it
    ok = fwOpen && Update.end(false);
    if (!ok) { snprintf(link.err, sizeof(link.err), "the file didn't check out"); if (fwOpen && Update.isRunning()) Update.abort(); }
    else { prefs.putUInt("upver", fwVer); prefs.remove("otabad"); }     // (otabad: report it if this one fails too)
    fwOpen = false;
  } else { if (fwOpen) Update.abort(); fwOpen = false; ok = true; }
  fwOk = ok; fwCmd = FW_NONE;
}
// The phone is installing one itself: that wins
static void fwYield() {
  if (fwOpen) { Update.abort(); fwOpen = false; }
  stopReq = true;
  unready();
}

static void takeSettings() {
  static share::Cfg c;                                       // zeroed; the worker is idle here
  cfg = &c; memset(&c, 0, sizeof(c));
  share::parsePath(S.sharePath, c); share::parseUser(S.shareUser, c);
  strlcpy(c.pass, S.sharePass, sizeof(c.pass));
}
static bool filledIn() { static share::Cfg t; return S.homeSsid[0] && share::parsePath(S.sharePath, t); }

// For the pod's screen: false = nothing to say. kind: gauge_render.h's HK_ values; frac < 0 = no progress to show.
// full: the whole screen, once you've parked after a drive, until it's tapped away.
enum Kind : uint8_t { K_NONE, K_WIFI, K_UP, K_DOWN, K_PARK, K_DONE, K_FAIL };
struct Screen { uint8_t kind; char big[24], small[28]; const char *note; float frac; bool full; };
static volatile bool hidden = false, still = false;
static bool screen(Screen &s, uint32_t now) {
  const uint8_t p = ph; const int32_t age = (int32_t)(now - phAt);
  if (driving) return false;
  s.kind = K_WIFI; s.note = "KEEP THE KEY ON"; s.frac = -1; s.full = arrived && still && !hidden;
  auto say2 = [&s](const char *b, const char *m) { snprintf(s.big, sizeof(s.big), "%s", b); snprintf(s.small, sizeof(s.small), "%s", m); };
  switch (p) {
    case PH_LOOK: say2("LOOKING", "FOR WI-FI"); return true;
    case PH_JOIN: say2("JOINING", "HOME WI-FI"); return true;
    case PH_LOGS: {
      s.kind = K_UP; say2("SENDING", "1 LOG");
      if (logN > 1) snprintf(s.small, sizeof(s.small), "LOG %d OF %d", (int)logI, (int)logN);
      float f = allSize ? (float)(allPast + nowDone) / allSize : 0;
      s.frac = f > 1 ? 1 : f;
      return true;
    }
    case PH_FWWAIT: s.kind = K_PARK; say2("UPDATE", ""); snprintf(s.small, sizeof(s.small), "%s FOUND", phVer); s.note = "PARK TO GET IT"; return true;
    case PH_FW:     s.kind = K_DOWN; say2("DOWNLOADING", ""); snprintf(s.small, sizeof(s.small), "UPDATE %s", phVer); s.frac = fwPct < 0 ? 0 : fwPct / 100.0f; return true;
    case PH_CHECK:  s.kind = K_DOWN; say2("CHECKING", ""); snprintf(s.small, sizeof(s.small), "UPDATE %s", phVer); s.frac = 1; return true;
    case PH_DONE:                                            // until you drive off if you've just arrived, else 10 s
      if ((!arrived || hidden) && age > 10000) return false;
      s.kind = K_DONE; say2("OK TO TURN OFF", "LOGS SENT"); s.note = "";
      if (uint32_t v = readyVer) snprintf(s.small, sizeof(s.small), "UPDATE %u.%u.%u READY", (unsigned)(v / 10000 % 100), (unsigned)(v / 100 % 100), (unsigned)(v % 100));
      return true;
    case PH_FAIL:
      if (age > 15000) return false;
      s.kind = K_FAIL; say2(failText, "NOTHING IS LOST"); s.note = "SEE THE PHONE PAGE"; return true;
  }
  return false;
}
static void tapped() {                                       // tapped away: done or failed goes, work in progress shrinks to the ring
  if (ph == PH_DONE || ph == PH_FAIL) phase(PH_NONE); else hidden = true;
}
// "Sync now" on the pod's Settings page, "Try it now" on the phone page: look for the network straight away, send
// what isn't there and look for firmware again. Nothing if it's at it already. (Both check it's set up first.)
static void tryNow() {
  if (phaseBusy()) return;
  phase(PH_LOOK); askNow = true; changed = true;
}

// in: the car and the pod right now (web_ui.h fills it in). Every 50 ms.
static void step(guard::Home h) {
  static uint32_t since = 0, lookAt = 0, nextLook = 0, slowAt = 0;
  static int looks = 0, chan = -1, fails = 0; static bool recSeen = false, joinFailed = false;
  const uint32_t now = millis();
  if (chan < 0) { chan = prefs.getUChar("hchan", 0); if (chan > 13) chan = 0; }   // the router's channel last time
  parkedNow = guard::parked(h.speedFresh, h.kmh, h.obd) == guard::PARKED_OK;
  if (h.speedFresh && h.kmh > guard::HOME_GONE_KMH) { arrived = true; failShown = false; hidden = false; }
  if (parkedNow) still = true; else if (h.speedFresh && h.kmh > 5) still = false;   // (a missing speed reading changes nothing)
  if ((ph == PH_DONE || ph == PH_FAIL) && h.speedFresh && h.kmh > guard::HOME_SLOW_KMH) phase(PH_NONE);   // off again
  driving = h.speedFresh && h.kmh > guard::HOME_SLOW_KMH;
  if (askNow) failShown = false;
  if (ph == PH_LOOK && !changed && st <= H_WAIT && (int32_t)(now - phAt) > 40000) {   // asked, but something's in the way (a scan, memory, no speed reading)
    askNow = false; say("Couldn't look for the network just now", true); phaseFail("CAN'T SYNC JUST NOW");
  }
  if (logx::open) recSeen = true;
  if (recSeen && !logx::open && st == H_WAIT) { recSeen = false; workLeft = true; }     // a drive just ended
  isSetUp = h.ready = S.homeOn && filledIn();
  h.work = workLeft || logx::open || (S.autoUpd && !fwDone);
  h.asked = askNow;
  if (changed) {                                             // new settings: start again with them
    changed = false; looks = 0; chan = 0; fails = 0; fwDone = false; workLeft = true; nextLook = now; badVer = prefs.getUInt("upbad", 0);
    if (st == H_LOOK || st == H_JOIN || st == H_ON) { stopReq = true; since = now; st = H_LEAVE; }
  }
  switch (st) {
    case H_OFF: if (h.ready) { st = H_WAIT; nextLook = now + 3000; } break;
    case H_WAIT: {
      if (!h.ready) { st = H_OFF; say(""); break; }
      // slowing down after a drive: have a look soon
      bool slow = !h.speedFresh || h.kmh <= guard::HOME_SLOW_KMH;
      if (!slow) slowAt = now;
      else if (slowAt && now - slowAt > 3000) { slowAt = 0; uint32_t t = max(now + 2000, lookAt + 20000); if ((int32_t)(nextLook - t) > 0) nextLook = t; }
      if ((!askNow && (int32_t)(now - nextLook) < 0) || !guard::homeLook(h)) break;
      if (!(WiFi.getMode() & WIFI_MODE_STA)) {
        // Joining a network with Bluetooth up needs modem sleep on (the Wi-Fi library stops the chip otherwise)
        WiFi.setSleep(true);
        if (!WiFi.mode(WIFI_AP_STA)) { say("Wi-Fi couldn't start for the home network", true); nextLook = now + 120000; askNow = false; break; }
        WiFi.setAutoReconnect(false);                        // when to try is decided here
      }
      // one quick look on the router's channel once it's known; every channel at first and now and then
      bool full = askNow || !chan || looks < 2 || looks % 8 == 0;
      looks++;
      WiFi.scanDelete();
      if (WiFi.scanNetworks(true, true, false, 120, full ? 0 : chan, S.homeSsid) == WIFI_SCAN_FAILED) { nextLook = now + 15000; break; }
      if (askNow) say("Looking for the network");
      since = lookAt = now; st = H_LOOK;
      break;
    }
    case H_LOOK: {
      int n = WiFi.scanComplete();
      if (n == WIFI_SCAN_RUNNING && now - since < 8000) break;
      int best = -1;
      for (int i = 0; i < n; i++) if (WiFi.SSID(i) == S.homeSsid && (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best))) best = i;
      if (best < 0 || WiFi.RSSI(best) < -85) {
        if (askNow) say(best < 0 ? "Didn't find that network (it has to be 2.4 GHz)" : "The network is too weak here", true), phaseFail(best < 0 ? "WI-FI NOT FOUND" : "WI-FI TOO WEAK");
        else if (st != H_OFF && !msgBad) say("Not at home");
        askNow = false; WiFi.scanDelete(); st = H_WAIT;
        nextLook = now + (looks < 3 ? 12000 : 30000);
        break;
      }
      { int c = WiFi.channel(best); if (c != chan) prefs.putUChar("hchan", (uint8_t)c); chan = c; }
      uint8_t bss[6]; memcpy(bss, WiFi.BSSID(best), 6);
      WiFi.scanDelete();
      if (guard::homeLeave(h)) { st = H_WAIT; nextLook = now + 15000; break; }
      say("Joining");
      WiFi.begin(S.homeSsid, S.homePass[0] ? S.homePass : nullptr, chan, bss);
      if (ph != PH_DONE && !failShown) phase(PH_JOIN);
      since = now; st = H_JOIN;
      break;
    }
    case H_JOIN:
      if (WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0)) {
        if (WiFi.localIP()[0] == 192 && WiFi.localIP()[1] == 168 && WiFi.localIP()[2] == 4) {
          say("Your home network uses 192.168.4.x, the same as the pod's own: it can't be on both", true); phaseFail("HOME WI-FI FAILED");
          askNow = false; workLeft = false; fwDone = true; since = now; st = H_LEAVE; break;
        }
        askNow = false;
        takeSettings(); wantFw = S.autoUpd;
        Serial.printf("[home] on \"%s\", %s, %d dBm, internal RAM %u KB free\n", S.homeSsid, WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), (unsigned)h.freeKB);
        if (!startWorker()) { working = false; say("Not enough memory", true); phaseFail("LOGS NOT SENT"); since = now; st = H_LEAVE; break; }
        since = now; st = H_ON;
      } else if (now - since > 15000 || guard::homeLeave(h)) {
        if (!guard::homeLeave(h)) { joinFailed = true; say("Couldn't join: check the network's password", true); phaseFail("HOME WI-FI FAILED"); }
        askNow = false; since = now; st = H_LEAVE;
      }
      break;
    case H_ON:
      askNow = false;
      if (WiFi.status() != WL_CONNECTED || guard::homeLeave(h)) { if (WiFi.status() != WL_CONNECTED) say("Out of range"); stopReq = true; since = now; st = H_LEAVE; }
      else if (!working) { since = now; st = H_LEAVE; }
      break;
    case H_LEAVE:                                            // wait for the worker (up to about 20 s if the server went silent), then drop the network
      stopReq = true;
      if (phaseBusy() && ph != PH_LOOK) phase(PH_NONE);
      if (working) break;
      WiFi.disconnect(false);
      st = h.ready ? H_WAIT : H_OFF;
      fails = lastFailed || joinFailed ? fails + 1 : 0;
      nextLook = now + (!fails ? 20000 : fails > 3 ? 300000 : 60000);
      lastFailed = joinFailed = false;
      break;
  }
}

}  // namespace home
