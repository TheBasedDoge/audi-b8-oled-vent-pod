// =====================================================================
//  S5 Gauge Pod - Wi-Fi access point + web UI
//
//  The pod makes its own network (S.apSsid / S.apPass). Join it from the phone
//  and open http://192.168.4.1 (or http://s5pod.local).
//  The page itself is tools/web/index.html, gzipped into web_page.h.
//  The server runs in its own task on core 0. Anything that has to touch the
//  display or the sensor is handed to the UI loop through the web:: request flags.
//
//  Included from the .ino after its globals, which it reads directly.
// =====================================================================
#pragma once
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <esp_heap_caps.h>
#include "web_page.h"
#include "home_link.h"          // home Wi-Fi: logs to a shared folder, firmware from it

namespace web {

// On the pod's own address only: when it's on the home network too, nobody there can open this page
static WebServer server(IPAddress(192, 168, 4, 1), 80);
static volatile uint32_t usedAt = 0;                 // the page last asked for something
static volatile int  reqPage = 0;          // +1 / -1
static volatile bool reqPeak = false, reqRezero = false, reqFaces = false, reqRestart = false, reqLogStop = false;
static volatile bool reqRunsClear = false;
static volatile uint32_t reqClock = 0;               // unix time from the phone, for the UI loop to set
// firmware update over Wi-Fi (the loop shows the progress and closes the log)
static volatile bool updating = false;
static volatile int  updPct = -1;
static bool up = false;
static volatile bool failed = false;          // the access point or the server task didn't start

static String jesc(const char *t);
static String jnum(float v, int dec) { char b[24]; dtostrf(v, 0, dec, b); return String(b); }
static String jobd(int f, int dec) { return obd::fresh(f, obd::ageFor(f)) ? jnum(obd::val[f], dec) : String("null"); }

static void sendJson(const String &s) {
  usedAt = millis() | 1;
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", s);
}

static void hLive() {
  bool demo = isDemo();
  String s;
  s.reserve(900);
  s += "{\"psi\":"; s += jnum(gPsiFilt, 2);
  s += ",\"text\":"; s += jnum(gPsiText, 2);
  s += ",\"peak\":"; s += jnum(gPeakPsi, 2);
  s += ",\"vsig\":"; s += jnum(gVsensPin * SIG_DIV_RATIO, 3);
  s += ",\"zero\":"; s += jnum(gZero, 3);
  s += ",\"fault\":"; s += gSensorFault ? "true" : "false";
  s += ",\"src\":\""; s += demo ? "demo" : gBoostObd ? "obd" : "sender"; s += "\"";
  { char tm = obd::transMode(); s += ",\"trans\":\""; if (tm) s += tm; s += "\""; }
  s += ",\"dmode\":"; s += obd::driveMode();
  s += ",\"demo\":"; s += demo ? "true" : "false";
  s += ",\"v\":{";
  s += "\"rpm\":" + jobd(obd::F_RPM, 0);
  s += ",\"thr\":" + jobd(obd::F_THR, 0);
  s += ",\"iat\":" + (obd::cacFromIat ? jobd(obd::F_IAT, 0) : jobd(obd::F_CAC, 0));
  s += ",\"clt\":" + jobd(obd::F_CLT, 0);
  s += ",\"oil\":" + (obd::fresh(obd::F_OIL, obd::ageFor(obd::F_OIL)) ? jnum(obd::val[obd::F_OIL] + S.oilTrimF, 0) : String("null"));
  s += ",\"pedal\":" + jobd(obd::F_PEDAL, 0);
  s += ",\"afr1\":" + jobd(obd::F_AFR1, 2) + ",\"afr2\":" + jobd(obd::F_AFR2, 2) + ",\"afrc\":" + jobd(obd::F_AFRCMD, 2);
  s += ",\"hpfp\":" + jobd(obd::F_HPFP, 0) + ",\"hpfps\":" + jobd(obd::F_HPFPSET, 0) + ",\"lpfp\":" + jobd(obd::F_LPFP, 0);
  { float i = idcNow(); s += ",\"idc\":" + (gr::has(i) ? jnum(i, 0) : String("null")); }
  s += ",\"cat1\":" + (obd::fresh(obd::F_CAT1, obd::ageFor(obd::F_CAT1)) ? jnum(obd::val[obd::F_CAT1], 0) : String("null"));
  s += ",\"cat2\":" + (obd::fresh(obd::F_CAT2, obd::ageFor(obd::F_CAT2)) ? jnum(obd::val[obd::F_CAT2], 0) : String("null"));
  s += ",\"amb\":" + (obd::fresh(obd::F_AMB, obd::ageFor(obd::F_AMB)) ? jnum(obd::val[obd::F_AMB], 0) : String("null"));
  s += ",\"pre\":" + (obd::fresh(obd::F_PRESC, obd::ageFor(obd::F_PRESC)) ? jnum(obd::val[obd::F_PRESC], 0) : String("null"));
  s += ",\"icp\":" + (obd::fresh(obd::F_ICPUMP, obd::ageFor(obd::F_ICPUMP)) ? jnum(obd::val[obd::F_ICPUMP], 0) : String("null"));
  s += ",\"clu\":" + (obd::fresh(obd::F_GBT1, obd::ageFor(obd::F_GBT1)) ? jnum(obd::val[obd::F_GBT1], 0) : String("null"));
  s += ",\"gbx\":" + (obd::fresh(obd::F_GBT2, obd::ageFor(obd::F_GBT2)) ? jnum(obd::val[obd::F_GBT2], 0) : String("null"));
  s += ",\"dif\":" + (obd::fresh(obd::F_DIFT2, obd::ageFor(obd::F_DIFT2)) ? jnum(obd::val[obd::F_DIFT2], 0) : String("null"));
  s += ",\"bypass\":" + jobd(obd::F_BYPASS, 1);
  s += ",\"bat\":" + jobd(obd::F_BAT, 2);
  s += ",\"tim\":" + jobd(obd::F_TIM, 1);
  s += ",\"map\":" + jobd(obd::F_MAP, 1);
  s += ",\"mapc\":" + jobd(obd::F_MAPCMD, 1);
  s += ",\"knock\":" + jobd(obd::F_KNOCK, 1);
  s += ",\"kcyl\":"; s += obd::knockCyl;
  s += ",\"gear\":"; s += obd::fresh(obd::F_KMH, 1500) ? String(gearEst.gear) : String("null");
  s += ",\"baro\":" + (obd::fresh(obd::F_BARO, obd::ageFor(obd::F_BARO)) ? jnum(obd::val[obd::F_BARO], 0) : String("null"));
  s += ",\"kmh\":" + jobd(obd::F_KMH, 0);
  s += "},\"obd\":{\"state\":\""; s += obd::stateName(obd::state);
  s += "\",\"rate\":"; s += jnum(obd::rate, 1); s += "}";
  s += ",\"log\":{\"on\":"; s += S.logOn ? "true" : "false";
  s += ",\"open\":"; s += (logx::open || logx::active) ? "true" : "false";
  s += ",\"file\":\""; s += (logx::curName[0] ? logx::curName + 1 : ""); s += "\"";
  s += ",\"bytes\":"; s += logx::curBytes;
  s += ",\"held\":"; s += logx::held ? "true" : "false"; s += "}";
  if (alertOn >= 0) { s += ",\"warn\":{\"text\":\""; s += jesc(gWatch.a[alertOn].text); s += "\",\"red\":"; s += gWatch.a[alertOn].sev >= 2 ? "true" : "false"; s += "}"; }
  s += ",\"pulls\":"; s += pullHistN;
  {                                              // misfire counts per cylinder (null = not read / not offered)
    s += ",\"mis\":{\"ok\":"; s += (int)obd::misOk;
    s += ",\"age\":"; s += obd::misAt ? String((millis() - obd::misAt) / 1000) : String("null");
    s += ",\"cur\":["; for (int c = 0; c < 6; c++) { if (c) s += ","; int v = obd::misCur[c]; s += v >= 0 ? String(v) : String("null"); }
    s += "],\"avg\":["; for (int c = 0; c < 6; c++) { if (c) s += ","; int v = obd::misAvg[c]; s += v >= 0 ? String(v) : String("null"); }
    s += "]}";
  }
  s += ",\"mil\":"; if (obd::milAt) { s += "{\"on\":"; s += obd::milOn ? "true" : "false"; s += ",\"n\":"; s += (int)obd::milN; s += "}"; } else s += "null";
  s += ",\"runs\":"; s += runsVer;
  s += ",\"hv\":"; s += healthVer;
  s += ",\"cold\":"; s += gr::has(gColdOilF) ? jnum(gColdOilF, 0) : String("null");
  s += ",\"clock\":"; s += clockOk ? "true" : "false";
  s += ",\"perf\":{\"fps\":"; s += fps; s += ",\"gap\":"; s += loopGapShown;
  s += ",\"draw\":"; s += jnum(drawMs, 1); s += ",\"push\":"; s += jnum(pushMs, 1); s += "}";
  s += ",\"lights\":"; s += lightsOn ? "true" : "false";
  s += ",\"br\":"; s += brightness;
  s += ",\"page\":"; s += page;
  s += ",\"pages\":"; s += (int)gr::P_CYCLE;
  s += ",\"fps\":"; s += fps;
  s += ",\"g\":{\"imu\":"; s += hasIMU ? "true" : "false";
  s += ",\"state\":"; s += hasIMU ? gimu.state() : -1;
  s += ",\"fwd\":"; s += gimu.cal.fwdSrc;
  s += ",\"stops\":"; s += gimu.cal.upN;
  s += ",\"lat\":"; s += jnum(gimu.lat, 2);
  s += ",\"lon\":"; s += jnum(gimu.lon, 2);
  s += ",\"pk\":["; s += jnum(gimu.pkL, 2); s += ","; s += jnum(gimu.pkR, 2); s += ",";
  s += jnum(gimu.pkAcc, 2); s += ","; s += jnum(gimu.pkBrk, 2); s += "]}";
  s += "}";
  sendJson(s);
}

static void hSettingsGet() {
  String s = "{";
  s += "\"vPerPsi\":" + jnum(S.vPerPsi, 4) + ",\"obdTrim\":" + String(S.obdTrim) + ",\"oilTrimF\":" + jnum(S.oilTrimF, 0);
  s += ",\"autoAlert\":" + String(S.autoAlert) + ",\"autoPull\":" + String(S.autoPull) + ",\"autoLaunch\":" + String(S.autoLaunch);
  s += ",\"autoWarm\":" + String(S.autoWarm) + ",\"warmOilF\":" + jnum(S.warmOilF, 0) + ",\"warmCltF\":" + jnum(S.warmCltF, 0);
  s += ",\"warmClutchF\":" + jnum(S.warmClutchF, 0) + ",\"warmGbxF\":" + jnum(S.warmGbxF, 0) + ",\"warmDiffF\":" + jnum(S.warmDiffF, 0);
  s += ",\"perfRollout\":" + String(S.perfRollout) + ",\"obdLagMs\":" + jnum(S.obdLagMs, 0);
  s += ",\"trimPsi\":" + jnum(gPsiTrim, 2) + ",\"trimN\":" + String((unsigned)gTrimN);
  s += ",\"redPsi\":" + jnum(S.redPsi, 0) + ",\"shiftRpm\":" + jnum(S.shiftRpm, 0) + ",\"redlineRpm\":" + jnum(S.redlineRpm, 0) + ",\"peakHoldS\":" + jnum(S.peakHoldS, 0);
  s += ",\"telltale\":" + String(S.telltale) + ",\"digital\":" + String(S.digital) + ",\"nightTheme\":" + String(S.nightTheme);
  s += ",\"brightDay\":" + String(S.brightDay) + ",\"brightDimMin\":" + String(S.brightDimMin) + ",\"brightDimMax\":" + String(S.brightDimMax);
  s += ",\"logOn\":" + String(S.logOn) + ",\"logEngineOnly\":" + String(S.logEngineOnly) + ",\"logHz\":" + String(S.logHz);
  s += ",\"obdOn\":" + String(S.obdOn) + ",\"obdName\":\"" + jesc(S.obdName) + "\"";   // escaped: a quote in a name broke the page
  s += ",\"wifiOn\":" + String(S.wifiOn) + ",\"apSsid\":\"" + jesc(S.apSsid) + "\",\"apPass\":\"" + jesc(S.apPass) + "\"";
  {                                              // which firmware is running
    const esp_partition_t *run = esp_ota_get_running_partition();
        s += ",\"fw\":{\"version\":\"" FW_VERSION "\",\"built\":\"" __DATE__ " " __TIME__ "\",\"slot\":\""; s += run ? run->label : "?";
    s += "\",\"trial\":"; s += fwTrial ? "true" : "false";
    s += ",\"rolledBack\":"; s += esp_ota_get_last_invalid_partition() ? "true" : "false"; s += "}";
  }
  s += "}";
  sendJson(s);
}

static float argf(const char *k, float def, float lo, float hi) {
  if (!server.hasArg(k)) return def;
  float v = server.arg(k).toFloat();
  return (v >= lo && v <= hi) ? v : def;
}
static bool argb(const char *k, bool def) { return server.hasArg(k) ? server.arg(k) == "1" : def; }

static void hSettingsPost() {
  Settings old = S;
  S.vPerPsi   = argf("vPerPsi", S.vPerPsi, 0.02f, 0.3f);
  S.redPsi    = argf("redPsi", S.redPsi, 5, 30);
  S.shiftRpm  = argf("shiftRpm", S.shiftRpm, 3000, 8000);
  S.redlineRpm = argf("redlineRpm", S.redlineRpm, 3000, 8000);
  S.peakHoldS = argf("peakHoldS", S.peakHoldS, 0, 120);
  S.telltale  = argb("telltale", S.telltale);
  S.digital   = argb("digital", S.digital);
  S.nightTheme = argb("nightTheme", S.nightTheme);
  S.brightDay = (uint8_t)argf("brightDay", S.brightDay, 10, 255);
  S.brightDimMin = (uint8_t)argf("brightDimMin", S.brightDimMin, 5, 255);
  S.brightDimMax = (uint8_t)argf("brightDimMax", S.brightDimMax, 5, 255);
  if (S.brightDimMin > S.brightDimMax) { uint8_t t = S.brightDimMin; S.brightDimMin = S.brightDimMax; S.brightDimMax = t; }   // entered the wrong way round
  S.obdTrim   = argb("obdTrim", S.obdTrim);
  S.oilTrimF  = argf("oilTrimF", S.oilTrimF, -30, 30);
  S.autoAlert = argb("autoAlert", S.autoAlert);
  S.autoPull  = argb("autoPull", S.autoPull);
  S.autoLaunch = argb("autoLaunch", S.autoLaunch);
  S.autoWarm  = argb("autoWarm", S.autoWarm);
  S.warmOilF  = argf("warmOilF", S.warmOilF, 60, 250);
  S.warmCltF  = argf("warmCltF", S.warmCltF, 60, 250);
  S.warmClutchF = argf("warmClutchF", S.warmClutchF, 60, 250);
  S.warmGbxF  = argf("warmGbxF", S.warmGbxF, 60, 250);
  S.warmDiffF = argf("warmDiffF", S.warmDiffF, 60, 250);
  S.perfRollout = argb("perfRollout", S.perfRollout);
  S.obdLagMs  = argf("obdLagMs", S.obdLagMs, 0, 500);
  S.logOn     = argb("logOn", S.logOn);
  S.logEngineOnly = argb("logEngineOnly", S.logEngineOnly);
  S.logHz     = (uint8_t)argf("logHz", S.logHz, 1, 25);
  S.obdOn     = argb("obdOn", S.obdOn);
  if (server.hasArg("obdName")) strlcpy(S.obdName, server.arg("obdName").c_str(), sizeof(S.obdName));
  S.wifiOn    = argb("wifiOn", S.wifiOn);
  if (server.hasArg("apSsid") && server.arg("apSsid").length() >= 1) strlcpy(S.apSsid, server.arg("apSsid").c_str(), sizeof(S.apSsid));
  if (server.hasArg("apPass") && server.arg("apPass").length() >= 8) strlcpy(S.apPass, server.arg("apPass").c_str(), sizeof(S.apPass));
  settingsSave(prefs);
  obd::enabled = S.obdOn;
  strlcpy(obd::nameFilter, S.obdName, sizeof(obd::nameFilter));
  if (old.redPsi != S.redPsi || old.shiftRpm != S.shiftRpm || old.redlineRpm != S.redlineRpm ||
      old.telltale != S.telltale || old.digital != S.digital) reqFaces = true;
  bool restart = old.wifiOn != S.wifiOn || strcmp(old.apSsid, S.apSsid) || strcmp(old.apPass, S.apPass);
  Serial.printf("[web] settings saved%s\n", restart ? " (Wi-Fi change needs a restart)" : "");
  sendJson(String("{\"ok\":true,\"restart\":") + (restart ? "true" : "false") + "}");
}

static void hCmd() {
  String d = server.arg("do");
  if (d == "peak") reqPeak = true;
  else if (d == "rezero") {                      // said here too, so the page can tell you
    if (rezeroBlocked()) { server.send(409, "application/json", "{\"ok\":false,\"error\":\"The engine is running. Switch it off (ignition on) to re-zero.\"}"); return; }
    reqRezero = true;
  }
  else if (d == "page") reqPage = server.arg("n").toInt() < 0 ? -1 : 1;
  else if (d == "logstop") reqLogStop = true;
  else if (d == "forget") { obd::savedAddr[0] = 0; prefs.remove("obdaddr2"); if (obd::client) obd::client->disconnect(); }
  else if (d == "defaults") { settingsClear(prefs); obd::enabled = S.obdOn; reqFaces = true; home::changed = true; }
  else if (d == "restart") reqRestart = true;
  else if (d == "glevel") gReqGLevel = true;
  else if (d == "gforget") gReqGForget = true;
  else if (d == "gpeak") gReqGPeak = true;
  else if (d == "runsclear") reqRunsClear = true;
  else if (d == "formatflash") {                 // only offered after the internal flash failed to mount
    if (!logx::formatFlash()) { server.send(400, "application/json", "{\"ok\":false,\"error\":\"Not formatted: the internal storage is working, or the format failed.\"}"); return; }
    Serial.println(F("[log] internal flash formatted from the web page: restarting"));
    reqRestart = true;
  }
  else { server.send(400, "application/json", "{\"ok\":false}"); return; }
  sendJson("{\"ok\":true}");
}

static void hLogs() {
  using namespace logx;
  String s = "{\"fs\":"; s += fsOk ? "true" : "false";
  s += ",\"on\":"; s += S.logOn ? "true" : "false";
  s += ",\"open\":"; s += (logx::open || active) ? "true" : "false";
  s += ",\"held\":"; s += held ? "true" : "false";
  s += ",\"file\":\""; s += (curName[0] ? curName + 1 : ""); s += "\"";
  s += ",\"bytes\":"; s += curBytes;
  s += ",\"dropped\":"; s += dropped;
  s += ",\"worstMs\":"; s += worstWriteMs;
  s += ",\"err\":\""; s += jesc(lastErr); s += "\"";
  s += ",\"where\":\""; s += target().id; s += "\"";
  s += ",\"sd\":"; s += card.ok ? "true" : "false";
  s += ",\"flashBad\":"; s += flashBad ? "true" : "false";
  s += ",\"sdFreeKB\":"; s += freeKB[1];
  s += ",\"flashFreeKB\":"; s += freeKB[0];
  s += ",\"files\":[";
  // both places, newest first. Names only: the file being written is never opened here.
  struct E { String n; uint32_t size, k; const char *st; bool rec; uint32_t t; };
  std::vector<E> list;
  for (Store *st : {&card, &flash})
    forEachLog(*st, [&](const String &n, uint32_t k, uint32_t size) {
      bool rec = isRecording(*st, n);
      list.push_back({n, size, k, st->id, rec, rec ? 0u : fileTime(*st, n)});   // when the drive ended (0 = not known)
    });
  if (logx::open && cur && curName[0]) {                   // make sure the one being recorded is there
    bool have = false;
    for (auto &e : list) if (e.rec) have = true;
    if (!have) list.push_back({String(curName + 1), curBytes, logNum(String(curName + 1)), cur->id, true, 0u});
  }
  std::sort(list.begin(), list.end(), [](const E &a, const E &b) { return a.k > b.k; });
  // each drive's summary, if the log task has made it yet (drives.idx on each storage)
  struct SumE { char n[24]; const char *st; dsum::Sum x; };
  std::vector<SumE> sums;                        // one block (in PSRAM once it's past 4 KB), no small allocations
  for (Store *st : {&card, &flash}) forEachSum(*st, [&](const char *nm, const dsum::Sum &x) {
    SumE e; strlcpy(e.n, nm, sizeof(e.n)); e.st = st->id; e.x = x; sums.push_back(e); });
  bool first = true;
  for (auto &e : list) {
    if (!first) s += ",";
    first = false;
    s += "{\"n\":\"" + e.n + "\",\"s\":" + String(e.size) + ",\"at\":\"" + e.st + "\",\"rec\":" + (e.rec ? "true" : "false") + ",\"t\":" + String(e.t);
    for (auto &m : sums) if (e.n == m.n && !strcmp(m.st, e.st)) {
      s += ",\"sum\":{\"secs\":" + String(m.x.secs) + ",\"mi\":" + String(m.x.miles, 1) + ",\"pulls\":" + String(m.x.pulls);
      s += ",\"peak\":" + String(m.x.peak, 1) + ",\"rpm\":" + String(m.x.maxRpm) + ",\"warn\":\"" + jesc(m.x.warn) + "\"}";
      break;
    }
    s += "}";
  }
  s += "]}";
  sendJson(s);
}

static bool safeName(const String &n) {
  if (!logx::logNum(n) || n.length() > 20) return false;
  for (char c : n) if (!(isalnum((unsigned char)c) || c == '_' || c == '.')) return false;
  return true;
}

static void hLogGet() {
  String n = server.arg("f");
  logx::Store &st = *logx::storeById(server.arg("at"));
  if (!st.ok || !safeName(n)) { server.send(404, "text/plain", "No such log"); return; }
  if (logx::isRecording(st, n)) { server.send(409, "text/plain", "Still recording: stop the log first"); return; }
  File f = st.fs->open("/" + n, FILE_READ);
  if (!f) { server.send(404, "text/plain", "No such log"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + n + "\"");
  server.streamFile(f, "text/csv");
  f.close();
}

static void hLogDel() {
  String n = server.arg("f");
  logx::Store &st = *logx::storeById(server.arg("at"));
  bool ok = st.ok && safeName(n) && !logx::isRecording(st, n) && st.fs->remove("/" + n);
  if (ok) logx::refreshFree();
  sendJson(String("{\"ok\":") + (ok ? "true" : "false") + "}");
}

static String jesc(const char *t) {         // JSON string escape (adapter text can hold anything)
  String o;
  for (const char *c = t; *c; c++) {
    if (*c == '"' || *c == '\\') { o += '\\'; o += *c; }
    else if ((uint8_t)*c < 0x20) o += ' ';
    else o += *c;
  }
  return o;
}

static void hObd() {
  String s = "{\"state\":\""; s += obd::stateName(obd::state);
  s += "\",\"released\":"; s += obd::released ? "true" : "false";
  s += ",\"msg\":\""; s += jesc(obd::lastMsg);
  s += "\",\"dev\":\""; s += jesc(obd::devName);
  s += "\",\"addr\":\""; s += obd::devAddr;
  s += "\",\"rate\":"; s += jnum(obd::rate, 1);
  s += ",\"cacFromIat\":"; s += obd::cacFromIat ? "true" : "false";
  s += ",\"elm\":\""; s += jesc(obd::elmVer);
  s += "\",\"proto\":\""; s += jesc(obd::proto);
  s += "\",\"ecu\":"; s += obd::ecuHeader ? "true" : "false";
  s += ",\"suffix\":"; s += obd::useSuffix ? "true" : "false";
  s += ",\"suffix22\":"; s += obd::suffix22 ? "true" : "false";
  s += ",\"suffixMulti\":"; s += obd::suffixMulti ? "true" : "false";
  s += ",\"msSfx\":"; s += jnum(obd::msSfx, 0); s += ",\"msPlain\":"; s += jnum(obd::msPlain, 0);
  s += ",\"nSfx\":"; s += (unsigned)obd::nSfx; s += ",\"nPlain\":"; s += (unsigned)obd::nPlain;
  // polling: [request, asked ms, asked ms on boost, got ms at cruise, got ms on boost, state, flags]
  // (state 0 polled / 1 dropped / 2 not used; flags 1 = waits during a pull, 2 = only when stopped)
  s += ",\"poll\":[[\""; s += obd::speedInFast ? "010C0D" : "010C"; s += "\",0,0,";
  s += jnum(obd::fastGotMs[0], 0); s += ","; s += jnum(obd::fastGotMs[1], 0); s += ",0,0]";
  for (const obd::Slow &q : obd::slowList) {
    s += ",[\""; s += q.cmd; s += "\","; s += (unsigned long)q.periodMs; s += ","; s += (unsigned)(q.boostMs ? q.boostMs : 0); s += ",";
    s += jnum(q.gotMs[0], 0); s += ","; s += jnum(q.gotMs[1], 0); s += ","; s += obd::pollState(q); s += ",";
    s += (obd::pullPaused(q) ? 1 : 0) | (obd::stoppedOnly(q) ? 2 : 0); s += "]";
  }
  s += "]";
  // gearbox temperatures (degC, candidates: 221259 / 125A / 125B) and the odometer (km)
  s += ",\"gbt\":[";
  for (int i = 0; i < 3; i++) {
    int f = obd::F_GBT1 + i; if (i) s += ",";
    if (obd::fresh(f, obd::ageFor(f))) s += jnum((obd::val[f] - 32) / 1.8f, 0); else s += "null";
  }
  s += "],\"odo\":"; if (obd::odoAt && millis() - obd::odoAt < 180000) s += (unsigned long)obd::odoKm; else s += "null";
  s += ",\"dift\":[";
  for (int i = 0; i < 2; i++) {
    int f = obd::F_DIFT1 + i; if (i) s += ",";
    if (obd::fresh(f, obd::ageFor(f))) s += jnum((obd::val[f] - 32) / 1.8f, 0); else s += "null";
  }
  s += "],\"dmode\":"; s += obd::driveMode();
  s += ",\"epb\":"; s += obd::parkBrake();
  s += ",\"brake\":"; s += obd::brakeOn();
  s += ",\"car\":"; { uint32_t c = obd::carNow(); if (c && millis() - obd::carClockAt < 1200000) s += (unsigned long)c; else s += "null"; }
  s += ",\"tz\":"; if (tzOff != INT32_MIN) s += tzOff; else s += "null";
  s += ",\"clockSrc\":"; s += clockSrc;
  { char tm = obd::transMode(); s += ",\"trans\":\""; if (tm) s += tm; s += "\""; }
  s += ",\"log\":[";
  {
    static char lines[OBD_LOG_N][OBD_LOG_LEN];
    int n = obd::logCopy(lines, OBD_LOG_N);
    for (int i = 0; i < n; i++) { if (i) s += ","; s += "\""; s += jesc(lines[i]); s += "\""; }
  }
  s += "]";
  s += ",\"pids\":\"";
  for (int pid = 1; pid < 0x80; pid++) if (obdp::supported(obd::supportedMask, pid) && (pid & 0x1F)) { char b[4]; snprintf(b, sizeof(b), "%02X ", pid); s += b; }
  s += "\",\"reply\":";
  if (obd::consoleDone) {
    String r = obd::consoleReply; r.replace("\\", "\\\\"); r.replace("\"", "\\\""); r.replace("\n", "\\n");
    s += "\"" + r + "\"";
    obd::consoleDone = false;
  } else s += "null";
  s += "}";
  sendJson(s);
}

static void hObdCmd() {
  String c = server.arg("c");
  c.toUpperCase();
  if (c.length() < 2 || c.length() > 40) { sendJson("{\"ok\":false,\"error\":\"2 to 40 characters.\"}"); return; }
  if (obd::dampOn) { sendJson("{\"ok\":false,\"error\":\"The damper test is running: stop it first.\"}"); return; }
  if (obd::consolePending) { sendJson("{\"ok\":false,\"error\":\"The adapter is still busy with the last command.\"}"); return; }
  if (const char *why = obd::consoleCheck(c.c_str())) { sendJson(String("{\"ok\":false,\"error\":\"") + why + "\"}"); return; }
  strlcpy(obd::consoleCmd, c.c_str(), sizeof(obd::consoleCmd));
  obd::consoleDone = false;
  obd::consolePending = true;
  sendJson("{\"ok\":true}");
}

static void hRoot() {
  usedAt = millis() | 1;
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html", (const char *)WEB_PAGE_GZ, WEB_PAGE_GZ_LEN);
}

// ---------------------------------------------------------------- firmware update
// POST /api/update with the app .bin (Arduino IDE: Sketch > Export Compiled Binary, the
// "S5GaugePod_Test.ino.bin"). It's written to the other app slot while this build keeps
// running; the pod restarts into it only if the whole file arrived and checks out. The new
// build is then on trial: if it crashes or hangs before it has run 30 s, the bootloader goes
// back to this one by itself (see otaConfirm in the sketch).
static String updErr;
static size_t updSize = 0, updDone = 0;
static void hUpdateChunk() {
  HTTPUpload &u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    updErr = ""; updDone = 0; updPct = 0;
    home::fwYield();                             // a fetch from the share stops for this one
    updSize = (size_t)server.header("X-Size").toInt();
    const char *notParked = guard::parkedError(guard::parked(obd::fresh(obd::F_KMH, 3000), obd::val[obd::F_KMH], obd::state == obd::S_RUN), "Update");
    if (notParked) updErr = notParked;
    else if (!Update.begin(updSize ? updSize : UPDATE_SIZE_UNKNOWN, U_FLASH)) updErr = String("Not enough room: ") + Update.errorString();
    else { updating = true; Serial.printf("[ota] receiving %s (%u bytes)\n", u.filename.c_str(), (unsigned)updSize); }
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (updErr.length()) return;
    if (updDone == 0) {                          // first block: an app image, not the merged / bootloader file
      const uint8_t *b = u.buf;
      bool app = u.currentSize >= 36 && b[0] == 0xE9 && b[32] == 0x32 && b[33] == 0x54 && b[34] == 0xCD && b[35] == 0xAB;
      if (!app) { updErr = "That isn't the app firmware. Use S5GaugePod_Test.ino.bin, not the .merged, .bootloader or .partitions file."; Update.abort(); updating = false; return; }
    }
    if (Update.write(u.buf, u.currentSize) != u.currentSize) { updErr = String("Write failed: ") + Update.errorString(); Update.abort(); updating = false; return; }
    updDone += u.currentSize;
    if (updSize) updPct = (int)(updDone * 100 / updSize);
  } else if (u.status == UPLOAD_FILE_END) {
    if (updErr.length()) return;
    if (!Update.end(true)) { updErr = String("The file didn't check out: ") + Update.errorString(); updating = false; }
    else Serial.printf("[ota] %u bytes written and checked\n", (unsigned)updDone);
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    Update.abort(); updErr = "The upload was interrupted. Nothing was changed."; updating = false;
  }
}
static void hUpdateDone() {
  if (updErr.length() || !Update.isFinished()) {
    if (!updErr.length()) updErr = "The upload didn't finish. Nothing was changed.";
    Serial.printf("[ota] failed: %s\n", updErr.c_str());
    updating = false; updPct = -1;
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"" + jesc(updErr.c_str()) + "\"}");
    return;
  }
  sendJson("{\"ok\":true}");
  prefs.remove("otabad");                        // a fresh install: report the next failure again
  updPct = 100;
  reqRestart = true;                             // the loop closes the log, then restarts into the new build
}

// The last pulls (newest first) and how much the usual-boost curve has learned
static void hPulls() {
  auto n = [](float v, int dec) { return gr::has(v) ? jnum(v, dec) : String("null"); };
  String s = "{\"usual\":["; 
  for (int i = 0; i < watch::NB; i++) {
    if (i) s += ",";
    s += "{\"rpm\":" + String(2500 + i * 500) + ",\"psi\":" + (gWatch.curve.n[i] ? jnum(gWatch.curve.psi[i], 1) : String("null")) + ",\"n\":" + String(gWatch.curve.n[i]) + "}";
  }
  s += "],\"learned\":" + String(gWatch.curve.pulls) + ",\"pulls\":[";
  int cnt = pullHistN < 10 ? pullHistN : 10;
  for (int k = 0; k < cnt; k++) {
    const gr::PullSum &p = pullHist[(pullHistN - 1 - k) % 10];
    if (k) s += ",";
    s += "{\"ago\":" + String((millis() - p.endMs) / 1000);
    s += ",\"dur\":" + jnum(p.durS, 1) + ",\"gears\":\"" + String(p.gears) + "\"";
    s += ",\"kmh0\":" + jnum(p.kmh0, 0) + ",\"kmh1\":" + jnum(p.kmh1, 0);
    s += ",\"peak\":" + n(p.peakPsi, 1) + ",\"peakRpm\":" + jnum(p.peakRpm, 0) + ",\"obd\":" + n(p.obdPeak, 1) + ",\"tgt\":" + n(p.tgtPeak, 1);
    s += ",\"iat0\":" + n(p.iat0, 0) + ",\"iatMax\":" + n(p.iatMax, 0) + ",\"minTim\":" + n(p.minTiming, 1);
    s += ",\"knock\":" + n(p.knock, 1) + ",\"kcyl\":" + String(p.knockCyl);
    s += ",\"hpfpDef\":" + n(p.hpfpDef, 0) + ",\"hpfpMin\":" + n(p.hpfpMin, 0) + ",\"lpfpMin\":" + n(p.lpfpMin, 0);
    s += ",\"afrMax\":" + n(p.afrMax, 1) + ",\"afrOver\":" + n(p.afrOver, 1) + ",\"idcMax\":" + n(p.idcMax, 0) + ",\"catMax\":" + n(p.catMax, 0);
    s += ",\"bypassMin\":" + n(p.bypassMin, 1) + ",\"lonMax\":" + n(p.lonMax, 2);
    s += ",\"vsUsual\":" + n(p.vsNormal, 1) + ",\"held\":" + String(p.held ? "true" : "false") + ",\"slip\":" + String(p.slip ? "true" : "false") + "}";
  }
  s += "]}";
  sendJson(s);
}

// Identifier finder (OBD tab): status and the best candidates
static void hScanGet() {
  using namespace obd;
  static int idx[40];
  String s = "{\"mode\":"; s += (int)scanMode;
  s += ",\"hdr\":\""; s += scanHdr; s += "\"";
  char h[8];
  snprintf(h, sizeof(h), "%04X", scanFrom); s += ",\"from\":\""; s += h; s += "\"";
  snprintf(h, sizeof(h), "%04X", scanTo); s += ",\"to\":\""; s += h; s += "\"";
  s += ",\"done\":"; s += scanDone; s += ",\"total\":"; s += scanTotal;
  s += ",\"secs\":"; s += scanMode != SC_IDLE ? (millis() - scanStartMs) / 1000 : 0;
  s += ",\"msg\":\""; s += jesc(scanMsg); s += "\"";
  s += ",\"obd\":\""; s += stateName(state); s += "\"";
  s += ",\"mods\":[";
  {
    Mod ms[40]; int nm;
    portENTER_CRITICAL(&scanMux); nm = nMods; memcpy(ms, (const void *)mods, sizeof(Mod) * nm); portEXIT_CRITICAL(&scanMux);
    for (int i = 0; i < nm; i++) {
      char a[8], r[8]; snprintf(a, sizeof(a), "%03X", ms[i].a); snprintf(r, sizeof(r), "%03X", replyAddr(ms[i].a));
      if (i) s += ",";
      s += "{\"a\":\""; s += a; s += "\",\"r\":\""; s += r; s += "\",\"n\":\""; s += jesc(ms[i].name); s += "\"}";
    }
  }
  s += "]";
  portENTER_CRITICAL(&scanMux);
  int n = scanTab.n, ns = scanTab.ns;
  int m = (scanMode == SC_IDLE && scanTab.e) ? scanx::rank(scanTab, idx, 40) : 0;
  portEXIT_CRITICAL(&scanMux);
  s += ",\"found\":"; s += n;
  s += ",\"snaps\":[";
  for (int k = 0; k < ns; k++) { if (k) s += ","; s += "\""; s += jesc(scanTab.label[k]); s += "\""; }
  s += "],\"cands\":[";
  for (int i = 0; i < m; i++) {
    const scanx::Entry &x = scanTab.e[idx[i]];
    if (i) s += ",";
    snprintf(h, sizeof(h), "%04X", x.did);
    s += "{\"did\":\""; s += h; s += "\",\"score\":"; s += scanx::score(scanTab, x); s += ",\"v\":[";
    for (int k = 0; k < ns; k++) { char b[2 * scanx::MAXB + 2]; scanx::hex(x, k, b, sizeof(b)); if (k) s += ","; s += "\""; s += b; s += "\""; }
    s += "]}";
  }
  s += "]}";
  sendJson(s);
}
static void hScanPost() {
  using namespace obd;
  String d = server.arg("do");
  auto hexArg = [](const char *k, uint16_t def) { if (!server.hasArg(k)) return def; long v = strtol(server.arg(k).c_str(), nullptr, 16); return (v >= 0 && v <= 0xFFFF) ? (uint16_t)v : def; };
  // a scan pauses every reading (and so every warning) for minutes: not while driving
  if (d == "discover" || d == "snap" || d == "modules") {
    const char *notParked = guard::parkedError(guard::parked(fresh(F_KMH, 3000), val[F_KMH], state == S_RUN), "Scan");
    if (notParked) { sendJson(String("{\"ok\":false,\"error\":\"") + notParked + " A scan pauses every reading and warning.\"}"); return; }
  }
  if (dampOn && (d == "discover" || d == "snap" || d == "modules")) { sendJson("{\"ok\":false,\"error\":\"The damper test is running: stop it first.\"}"); return; }
  if (state != S_RUN && (d == "discover" || d == "snap" || d == "modules")) { sendJson("{\"ok\":false,\"error\":\"the car isn't answering (ignition on, OBD connected?)\"}"); return; }
  strlcpy(scanReqLabel, server.arg("label").c_str(), sizeof(scanReqLabel));
  if (d == "discover") {
    String h = server.arg("hdr"); h.toUpperCase();
    if (h.length() < 3 || h.length() > 6) h = "7E0";
    strlcpy(scanReqHdr, h.c_str(), sizeof(scanReqHdr));
    scanReqFrom = hexArg("from", 0x1000); scanReqTo = hexArg("to", 0x2FFF);
    if (scanReqTo < scanReqFrom) { uint16_t t = scanReqFrom; scanReqFrom = scanReqTo; scanReqTo = t; }
    scanReq = 1;
  } else if (d == "snap") scanReq = 2;
  else if (d == "stop") scanReq = 3;
  else if (d == "clear") scanReq = 4;
  else if (d == "modules") scanReq = 5;
  else { server.send(400, "application/json", "{\"ok\":false}"); return; }
  sendJson("{\"ok\":true}");
}
// every identifier that answered, every snapshot, as CSV (to look at on a computer)
static void hScanCsv() {
  using namespace obd;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"ident_scan.csv\"");
  server.send(200, "text/csv", "");
  String line = "header,did";
  for (int k = 0; k < scanTab.ns; k++) { line += ","; line += scanTab.label[k]; }
  line += ",score\n";
  server.sendContent(line);
  for (int i = 0; i < scanTab.n; i++) {
    const scanx::Entry &x = scanTab.e[i];
    char h[8]; snprintf(h, sizeof(h), "%04X", x.did);
    line = String(scanHdr) + "," + h;
    for (int k = 0; k < scanTab.ns; k++) { char b[2 * scanx::MAXB + 2]; scanx::hex(x, k, b, sizeof(b)); line += ","; line += b; }
    line += ","; line += scanx::score(scanTab, x); line += "\n";
    server.sendContent(line);
  }
  server.sendContent("");
}

// The phone's clock (sent by the page when it opens), so runs get a date
static void hTime() {
  uint32_t e = (uint32_t)strtoul(server.arg("s").c_str(), nullptr, 10);
  if (e < 1767225600UL) { server.send(400, "application/json", "{\"ok\":false}"); return; }   // before 2026: not a real time
  reqClock = e;
  sendJson("{\"ok\":true}");
}

// Performance runs: the last 30, newest first, and the best of each (with and without rollout)
// ECU self-tests (Mode 06): GET = the last results, POST = read them now
static void hSelfGet() {
  using namespace obd;
  static obdp::TestRec t[48]; int n; uint8_t ms[4], md[4]; bool mk;
  portENTER_CRITICAL(&selfMux);
  n = selfN; memcpy(t, selfTab, sizeof(obdp::TestRec) * n); memcpy(ms, monSince, 4); memcpy(md, monDrive, 4); mk = monKnown;
  portEXIT_CRITICAL(&selfMux);
  String s = "{\"busy\":"; s += (selfBusy || selfReq) ? "true" : "false";
  s += ",\"age\":"; if (selfAt) s += (millis() - selfAt) / 1000; else s += "null";
  s += ",\"obd\":\""; s += stateName(state); s += "\"";
  s += ",\"mon\":"; if (mk) { char b[64]; snprintf(b, sizeof(b), "{\"since\":[%u,%u,%u,%u],\"drive\":[%u,%u,%u,%u]}", ms[0], ms[1], ms[2], ms[3], md[0], md[1], md[2], md[3]); s += b; } else s += "null";
  s += ",\"tests\":[";
  for (int i = 0; i < n; i++) {
    char b[96]; snprintf(b, sizeof(b), "%s{\"mid\":%u,\"tid\":%u,\"uas\":%u,\"val\":%u,\"min\":%u,\"max\":%u}", i ? "," : "", t[i].mid, t[i].tid, t[i].uas, t[i].val, t[i].min, t[i].max);
    s += b;
  }
  s += "]}";
  sendJson(s);
}
static void hSelfPost() {
  if (obd::state != obd::S_RUN) { sendJson("{\"ok\":false,\"error\":\"the car isn't answering (ignition on, OBD connected?)\"}"); return; }
  if (obd::dampOn) { sendJson("{\"ok\":false,\"error\":\"The damper test is running: stop it first.\"}"); return; }
  obd::selfReq = true;
  sendJson("{\"ok\":true}");
}
// Trouble codes (the OBD tab; the pod's Settings page does the same)
static void hDtcGet() {
  String s; s.reserve(1200);
  static obd::Dtc tab[obd::DTC_MAX];
  char msg[64];
  portENTER_CRITICAL(&obd::dtcMux);
  int n = obd::dtcN; memcpy(tab, obd::dtcTab, sizeof(obd::Dtc) * n);
  uint8_t st = obd::dtcState, gap = obd::dtcGap; uint32_t at = obd::dtcAt;
  strlcpy(msg, obd::dtcMsg, sizeof(msg));
  portEXIT_CRITICAL(&obd::dtcMux);
  static const char *states[] = {"none", "reading", "read", "failed", "clearing", "cleared", "notcleared", "checking", "cameback", "unchecked", "partcleared", "unsure"};
  static_assert(sizeof(states) / sizeof(states[0]) == obd::D_STATES, "a name for every trouble-code state");
  s = "{\"state\":\""; s += states[st < obd::D_STATES ? st : 0];
  s += "\",\"stale\":"; s += obd::dtcStale(st) ? "true" : "false"; s += ",\"gap\":"; s += gap;
  s += ",\"msg\":\""; s += jesc(msg);
  s += "\",\"age\":"; s += at ? String((millis() - at) / 1000) : "null";
  s += ",\"codes\":[";
  for (int i = 0; i < n; i++) {
    char c[8]; dtcn::text(tab[i].raw, c);
    const char *nm = dtcn::name(tab[i].raw);
    if (i) s += ",";
    s += "{\"code\":\""; s += c; s += "\",\"kind\":"; s += tab[i].kind; s += ",\"ecu\":"; s += tab[i].ecu;
    s += ",\"name\":"; if (nm) { s += "\""; s += nm; s += "\""; } else s += "null";
    s += "}";
  }
  s += "]}";
  sendJson(s);
}
// The check engine history: GET = every entry (raw values: the page turns them into units), POST do=clear
static void hCelGet() {
  static cel::Book *b = (cel::Book *)ps_malloc(sizeof(cel::Book));
  if (!b || !gCel) { sendJson("{\"list\":[]}"); return; }
  portENTER_CRITICAL(&celMux); memcpy(b, gCel, sizeof(*b)); portEXIT_CRITICAL(&celMux);
  String s; s.reserve(6000);                     // over 4 KB = in PSRAM
  s = "{\"list\":[";
  for (int i = 0; i < b->n && i < cel::KEEP; i++) {
    const cel::Rec &r = b->r[i];
    if (i) s += ",";
    s += "{\"when\":"; s += r.when; s += ",\"gone\":"; s += (r.flags & cel::F_GONE) ? "true" : "false"; s += ",\"goneWhen\":"; s += r.goneWhen;
    s += ",\"ago\":"; if ((r.flags & cel::F_UNDATED) && r.boot == bootNo) s += (millis() - r.ms) / 1000; else s += "null";
    s += ",\"km\":"; s += r.odoKm; s += ",\"log\":"; s += r.logNo;
    s += ",\"first\":"; s += (r.flags & cel::F_FIRST) ? "true" : "false"; s += ",\"mil\":"; s += (r.flags & cel::F_MIL) ? "true" : "false";
    s += ",\"more\":"; s += (r.flags & cel::F_MORE) ? "true" : "false";
    s += ",\"codes\":[";
    for (int k = 0; k < r.n && k < cel::CODES; k++) {
      char c[8]; dtcn::text(r.code[k], c); const char *nm = dtcn::name(r.code[k]);
      if (k) s += ",";
      s += "{\"code\":\""; s += c; s += "\",\"kind\":"; s += r.kind[k] & 15; s += ",\"ecu\":"; s += r.kind[k] >> 4;
      s += ",\"name\":"; if (nm) { s += "\""; s += nm; s += "\""; } else s += "null"; s += "}";
    }
    s += "],\"ffCode\":"; if (r.ffCode) { char c[8]; dtcn::text(r.ffCode, c); s += "\""; s += c; s += "\""; } else s += "null";
    s += ",\"ff\":{"; bool any = false;
    for (int k = 0; k < cel::FF_N; k++) if (r.ffHave & (1u << k)) { if (any) s += ","; any = true; s += "\""; s += (int)cel::FF[k].pid; s += "\":"; s += r.ff[k]; }
    s += "},\"now\":[";
    for (int k = 0; k < cel::N_N; k++) { if (k) s += ","; if (r.now[k] == cel::NONE) s += "null"; else s += (int)r.now[k]; }
    s += "]}";
  }
  s += "]}";
  sendJson(s);
}
static void hCelPost() {
  if (server.arg("do") != "clear") { server.send(400, "application/json", "{\"ok\":false}"); return; }
  celClearReq = true; sendJson("{\"ok\":true}");
}
static void hDtcPost() {
  String d = server.arg("do");
  if (obd::released) { sendJson("{\"ok\":false,\"error\":\"OBD is released on the pod (Settings, OBD) for a phone app.\"}"); return; }
  if (obd::state != obd::S_RUN) { sendJson("{\"ok\":false,\"error\":\"The car isn't answering (ignition on, OBD connected?)\"}"); return; }
  if (obd::dtcBusy(obd::dtcState)) { sendJson("{\"ok\":false,\"error\":\"Busy: wait a moment.\"}"); return; }
  if (obd::dampOn) { sendJson("{\"ok\":false,\"error\":\"The damper test is running: stop it first.\"}"); return; }
  if (d == "clear") {
    guard::Parked pk = guard::parked(obd::fresh(obd::F_KMH, 3000), obd::val[obd::F_KMH], true);
    if (pk != guard::PARKED_OK) { sendJson(pk == guard::PARKED_MOVING ? "{\"ok\":false,\"error\":\"Only with the car stopped.\"}" : "{\"ok\":false,\"error\":\"No speed reading from the car just now. Try again in a few seconds.\"}"); return; }
    obd::dtcSet(obd::D_CLEARING, "clearing"); dtcAskAt = millis(); obd::dtcReq = 2;
  } else { obd::dtcSet(obd::D_READING, "reading"); dtcAskAt = millis(); obd::dtcReq = 1; }
  sendJson("{\"ok\":true}");
}
// The damper test (OBD tab): POST do=start / stop, GET = how it's going, /damper.csv = every reading
static void hDampGet() {
  static obd::Damp c; char msg[96];
  portENTER_CRITICAL(&obd::dampMux); memcpy((void *)&c, (const void *)&obd::damp, sizeof(c)); strlcpy(msg, obd::dampMsg, sizeof(msg)); portEXIT_CRITICAL(&obd::dampMux);
  bool on = obd::dampOn || obd::dampReq;
  uint32_t now = millis();
  String s; s.reserve(1400);
  s = "{\"on\":"; s += on ? "true" : "false";
  s += ",\"secs\":"; s += obd::dampOn ? (now - obd::dampStart) / 1000 : 0;
  s += ",\"half\":"; s += obd::DAMP_HALF_MS / 1000;
  s += ",\"msg\":\""; s += jesc(msg); s += "\"";
  s += ",\"opens\":" + String(c.opens) + ",\"drops\":" + String(c.drops) + ",\"resends\":" + String(c.resends) + ",\"late\":" + String(c.late);
  s += ",\"t1\":"; s += c.t1 == 0x8A ? 100 : c.t1 == 0x94 ? 200 : c.t1 == 0xC5 ? 500 : 0;
  s += ",\"parts\":[";
  for (int i = 0; i < 2; i++) {
    const obd::DampPart &p = c.part[i];
    if (i) s += ",";
    s += "{\"ms\":" + String(p.ms) + ",\"tries\":" + String(p.tries) + ",\"reads\":" + String(p.reads) + ",\"ans\":" + String(p.reads ? p.ansSum / p.reads : 0);
    s += ",\"ansMax\":" + String(p.ansMax) + ",\"all\":" + String(p.reads ? p.allSum / p.reads : 0) + ",\"gap\":" + String(p.gapMax) + ",\"engTries\":" + String(p.engTries) + ",\"engOk\":" + String(p.engOk) + "}";
  }
  s += "],\"v\":[";
  for (int b = 0; b < 4; b++) {
    if (b) s += ",";
    s += "{\"block\":" + String(obd::DAMP_BLOCK[b]) + ",\"age\":" + (c.at[b] ? String((now - c.at[b]) / 1000) : String("null")) + ",\"v\":[";
    for (int i = 0; i < 4; i++) { if (i) s += ","; s += (c.have[b] >> i & 1) ? jnum(c.v[b][i], 3) : String("null"); }
    s += "]}";
  }
  s += "],\"lo\":" + jnum(c.lo, 3) + ",\"hi\":" + jnum(c.hi, 3) + ",\"rows\":" + String((int)obd::dampRows) + "}";
  sendJson(s);
}
static void hDampPost() {
  if (server.arg("do") == "stop") { obd::dampStop = true; obd::dampReq = 0; sendJson("{\"ok\":true}"); return; }
  const char *why = nullptr;
  if (obd::released) why = "OBD is released on the pod (Settings, OBD) for a phone app.";
  else if (obd::state != obd::S_RUN) why = "The car isn't answering (ignition on, OBD connected?)";
  else if (obd::dampOn || obd::dampReq) why = "It's already running.";
  else if (obd::scanMode != obd::SC_IDLE || obd::dtcBusy(obd::dtcState)) why = "The adapter is busy with a scan or the trouble codes. Try again when that's done.";
  else why = guard::parkedError(guard::parked(obd::fresh(obd::F_KMH, 3000), obd::val[obd::F_KMH], true), "Start it");
  if (why) { sendJson(String("{\"ok\":false,\"error\":\"") + why + "\"}"); return; }
  obd::dampReq = 1;
  sendJson("{\"ok\":true}");
}
static void hDampCsv() {
  if (!obd::dampRow || !obd::dampRows) { server.send(404, "text/plain", "no damper readings yet"); return; }
  if (obd::dampOn) { server.send(409, "text/plain", "still running: stop the test first"); return; }
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.sendHeader("Content-Disposition", "attachment; filename=\"damper_test.csv\"");
  server.send(200, "text/csv", "");
  String out = "ms,block,v1,v2,v3,v4\n";
  const int n = obd::dampRows;
  for (int i = 0; i < n; i++) {
    const obd::DampRow &w = obd::dampRow[i];
    out += String(w.ms) + "," + String(w.block);
    for (int k = 0; k < 4; k++) { out += ","; if (w.have >> k & 1) out += jnum(w.v[k], 3); }
    out += "\n";
    if (out.length() > 1400) { server.sendContent(out); out = ""; }
  }
  if (out.length()) server.sendContent(out);
  server.sendContent("");
}
static void hCatsBin() {
  File f = FFat.open("/cats.bin", "r");
  if (!f) { server.send(404, "text/plain", "no catalyst results yet"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.streamFile(f, "application/octet-stream");
  f.close();
}

// Health trends: the whole record file (the page decodes it), and baseline / clear
static void hHealthBin() {
  File f = FFat.open("/health.bin", "r");
  if (!f) { server.send(404, "text/plain", "no pulls yet"); return; }
  server.sendHeader("Cache-Control", "no-store");
  server.streamFile(f, "application/octet-stream");
  f.close();
}
static void hHealthPost() {
  String d = server.arg("do");
  if (d == "baseline") healthReq = 1;
  else if (d == "clear") healthReq = 2;
  else { server.send(400, "application/json", "{\"ok\":false}"); return; }
  sendJson("{\"ok\":true}");
}

// ---------------------------------------------------------------- maintenance minder (Service tab)
// the web task's working copy of the list (PSRAM; internal RAM is kept for Wi-Fi)
static svc::Book *webBook() { static svc::Book *b = psBook(); return b; }
static void hSvcGet() {
  svc::Book *cp = webBook();
  if (!cp) { server.send(503, "application/json", "{\"ok\":false,\"error\":\"Out of memory\"}"); return; }
  svc::Book &c = *cp;
  svcSnapshot(c);
  uint32_t mi = odoMiNow(), today = todayDays();
  uint32_t at = obd::odoAt;
  bool live = at && millis() - at < 600000;
  String s;
  s.reserve(4096);
  s = "{\"odo\":" + String(mi) + ",\"odoLive\":" + (live ? "true" : "false") + ",\"today\":" + String(today);
  s += ",\"saveFail\":"; s += svcSaveFail ? "true" : "false";
  s += ",\"items\":[";
  for (int k = 0; k < c.n; k++) {
    const svc::Item &i = c.it[k];
    svc::Due d = svc::due(i, mi, today);
    if (k) s += ",";
    s += "{\"name\":\"" + jesc(i.name) + "\",\"short\":\"" + jesc(i.shortName) + "\",\"note\":\"" + jesc(i.note) + "\"";
    s += ",\"mi\":" + String(i.intMi) + ",\"mo\":" + String(i.intMo) + ",\"en\":" + String(i.enabled) + ",\"builtin\":" + String(i.builtin);
    s += ",\"defMi\":" + String((uint32_t)i.defMi * 100) + ",\"defMo\":" + String(i.defMo);
    s += ",\"lastMi\":" + String(i.lastMi) + ",\"lastDay\":" + String(i.lastDay);
    s += ",\"st\":" + String((int)d.st) + ",\"used\":" + String(d.used, 3);
    s += ",\"leftMi\":" + (d.haveMi ? String(d.leftMi) : String("null"));
    s += ",\"leftDays\":" + (d.haveDays ? String(d.leftDays) : String("null")) + "}";
  }
  s += "],\"hist\":[";
  for (int j = 0; j < c.nh; j++) {
    const svc::Hist &h = c.h[j];
    if (j) s += ",";
    s += "{\"day\":" + String(h.day) + ",\"mi\":" + String(h.mi) + ",\"item\":" + String(h.item == 255 ? -1 : (int)h.item);
    s += ",\"name\":\"" + jesc(h.name) + "\",\"note\":\"" + jesc(h.note) + "\"}";
  }
  s += "]}";
  sendJson(s);
}
static void hSvcPost() {
  // every argument first: reading one allocates, which mustn't happen with the lock held
  String d = server.arg("do");
  auto num = [](const char *a, long def) -> long { return server.hasArg(a) && server.arg(a).length() ? server.arg(a).toInt() : def; };
  auto txt = [](const char *a, char *out, size_t n) { out[0] = 0; if (server.hasArg(a)) snprintf(out, n, "%s", server.arg(a).c_str()); };
  const int k = (int)num("i", -1), j = (int)num("j", -1);
  const long aMi = num("mi", -1), aMo = num("mo", -1), aEn = num("en", -1), aLastMi = num("lastMi", -1), aLastDay = num("lastDay", -1);
  const bool hasName = server.hasArg("name"), hasShort = server.hasArg("short"), hasNote = server.hasArg("note");
  char nm[24], sh[16], nt[48];
  txt("name", nm, sizeof(nm)); txt("short", sh, sizeof(sh)); txt("note", nt, sizeof(nt));
  for (char *c = sh; *c; c++) if (*c >= 'a' && *c <= 'z') *c -= 32;   // the pod's font is in capitals
  const uint32_t today = todayDays(), odo = odoMiNow();
  const long aDay = num("day", today), aOdo = num("odo", odo);

  svc::Book *fp = webBook();                       // the default list, for "reset"
  if (!fp) { server.send(503, "application/json", "{\"ok\":false,\"error\":\"Out of memory\"}"); return; }
  svc::Book &f = *fp;
  if (d == "reset") svc::defaults(f);
  bool ok = true, items = false, hist = false;
  portENTER_CRITICAL(&svcMux);
  svc::Book &b = *gSvc;
  const bool inRange = k >= 0 && k < b.n;
  if (d == "set" && inRange) {                     // edit a job: any field that's sent
    svc::Item &i = b.it[k];
    if (hasName && nm[0]) memcpy(i.name, nm, sizeof(nm));
    if (hasShort && sh[0]) memcpy(i.shortName, sh, sizeof(sh));
    if (hasNote) memcpy(i.note, nt, sizeof(nt));
    if (aMi >= 0 && aMi <= 500000) i.intMi = (uint32_t)aMi;
    if (aMo >= 0 && aMo <= 240) i.intMo = (uint16_t)aMo;
    if (aEn >= 0) i.enabled = aEn ? 1 : 0;
    if (aLastMi >= 0 && aLastMi < 2000000) i.lastMi = (uint32_t)aLastMi;
    if (aLastDay >= 0 && aLastDay < 100000) i.lastDay = (uint32_t)aLastDay;
    items = true;
  } else if (d == "done" && inRange) {             // done today at the current odometer (or as given)
    ok = svc::markDone(b, k, aDay > 0 ? (uint32_t)aDay : 0, aOdo > 0 ? (uint32_t)aOdo : 0, nt);
    items = hist = ok;
  } else if (d == "add") {
    ok = svc::addItem(b, nm, sh, aMi > 0 ? (uint32_t)aMi : 0, aMo > 0 ? (uint16_t)aMo : 0) >= 0;
    items = ok;
  } else if (d == "del" && inRange) {
    ok = svc::delItem(b, k); items = hist = ok;
  } else if (d == "default" && inRange) {
    svc::toDefault(b.it[k]); items = true;
  } else if (d == "histclear") {                  // restoring a backup: its history replaces this one
    b.nh = 0; hist = true;
  } else if (d == "histdel") {
    ok = svc::delHist(b, j); hist = ok;
  } else if (d == "histadd") {                     // restoring a backup: one history entry
    svc::addHist(b, inRange ? k : -1, aDay > 0 ? (uint32_t)aDay : 0, aOdo > 0 ? (uint32_t)aOdo : 0, nt);
    if (nm[0]) { memcpy(b.h[0].name, nm, sizeof(b.h[0].name) - 1); b.h[0].name[sizeof(b.h[0].name) - 1] = 0; }
    hist = true;
  } else if (d == "reset") {                       // back to the default list (history kept, by name)
    memcpy(f.h, b.h, sizeof(f.h)); f.nh = b.nh;
    for (int x = 0; x < f.nh; x++) f.h[x].item = 255;
    memcpy(&b, &f, sizeof(b)); items = hist = true;
  } else ok = false;
  portEXIT_CRITICAL(&svcMux);
  if (items) svcItemsDirty = true;
  if (hist) svcHistDirty = true;
  if (!ok) { server.send(400, "application/json", "{\"ok\":false,\"error\":\"Not changed (the list is full, or that job can't be deleted).\"}"); return; }
  sendJson("{\"ok\":true}");
}

static void hRuns() {
  static RunStore c;                             // static: too big for the web task's stack
  portENTER_CRITICAL(&runsMux); c = gRuns; portEXIT_CRITICAL(&runsMux);
  auto one = [](const RunRec &x) {
    String s = "{\"kind\":" + String(x.kind) + ",\"t\":" + jnum(x.t, 2) + ",\"mph\":" + jnum(x.mph, 1);
    s += ",\"psi\":" + (gr::has(x.psi) ? jnum(x.psi, 1) : String("null"));
    s += ",\"amb\":" + (gr::has(x.ambF) ? jnum(x.ambF, 0) : String("null"));
    s += ",\"when\":" + String(x.when) + ",\"ago\":" + String((millis() - x.ms) / 1000);
    s += ",\"thisBoot\":" + String((x.flags & RF_UNDATED) ? "true" : "false");
    s += ",\"log\":" + String(x.logNo) + ",\"obd\":" + String((x.flags & RF_OBD) ? "true" : "false");
    s += ",\"rollout\":" + String((x.flags & RF_ROLLOUT) ? "true" : "false") + "}";
    return s;
  };
  String s = "{\"clock\":"; s += clockOk ? "true" : "false";
  s += ",\"rollout\":"; s += S.perfRollout ? "true" : "false";
  s += ",\"runs\":[";
  for (int i = 0; i < c.n && i < 30; i++) { if (i) s += ","; s += one(c.r[i]); }
  s += "],\"best\":[";
  bool first = true;
  for (int ro = 0; ro < 2; ro++) for (int k = 0; k < 3; k++) if (c.best[ro][k].t > 0) { if (!first) s += ","; first = false; s += one(c.best[ro][k]); }
  s += "]}";
  sendJson(s);
}

// ---------------------------------------------------------------- home Wi-Fi (Settings tab)
// The passwords go in but never come back out: only whether there is one.
static void hHomeGet() {
  using namespace home;
  char m[120], f[80], nm[24]; bool bad;
  portENTER_CRITICAL(&mux); strcpy(m, msg); strcpy(f, fwMsg); strcpy(nm, nowName); bad = msgBad; portEXIT_CRITICAL(&mux);
  static const char *states[] = {"off", "wait", "look", "join", "on", "leave"};
  String s = "{\"on\":"; s += S.homeOn ? "true" : "false";
  s += ",\"ssid\":\"" + jesc(S.homeSsid) + "\",\"hasPass\":" + (S.homePass[0] ? "true" : "false");
  s += ",\"path\":\"" + jesc(S.sharePath) + "\",\"user\":\"" + jesc(S.shareUser) + "\",\"hasSharePass\":" + (S.sharePass[0] ? "true" : "false");
  s += ",\"autoUpd\":"; s += S.autoUpd ? "true" : "false";
  s += ",\"st\":\""; s += states[st]; s += "\",\"msg\":\"" + jesc(m) + "\",\"bad\":" + (bad ? "true" : "false");
  s += ",\"ip\":\""; if (st == H_ON) s += WiFi.localIP().toString(); s += "\",\"rssi\":"; s += st == H_ON ? (int)WiFi.RSSI() : 0;
  s += ",\"waiting\":"; s += (int)waiting; s += ",\"sentLogs\":"; s += (int)sentLogs; s += ",\"sentKB\":"; s += (uint32_t)sent / 1024;
  s += ",\"okAgo\":"; s += okAt ? String((millis() - okAt) / 1000) : String("null");
  s += ",\"now\":\""; s += nm; s += "\",\"nowKB\":"; s += (uint32_t)nowDone / 1024; s += ",\"nowOf\":"; s += (uint32_t)nowSize / 1024;
  s += ",\"fw\":\"" + jesc(f) + "\",\"fwPct\":" + String((int)fwPct) + ",\"fwReady\":" + (readyVer ? "true" : "false") + "}";
  sendJson(s);
}
static void hHomePost() {
  if (server.arg("do") == "now") {
    if (!S.homeOn || !home::filledIn()) { sendJson("{\"ok\":false,\"error\":\"Fill in the network and the shared folder, switch it on and save first.\"}"); return; }
    home::changed = true; home::askNow = true;   // from the top: also looks for firmware again
    sendJson("{\"ok\":true}"); return;
  }
  auto txt = [](const char *a) { String v = server.arg(a); v.trim(); return v; };
  String ssid = txt("ssid"), path = txt("path"), user = txt("user"), pass = server.arg("pass"), spass = server.arg("sharePass");
  const bool on = argb("on", S.homeOn);
  static share::Cfg t;
  const char *why = nullptr;
  if (ssid.length() >= sizeof(S.homeSsid)) why = "That network name is too long.";
  else if (pass.length() >= sizeof(S.homePass) || spass.length() >= sizeof(S.sharePass)) why = "That password is too long.";
  else if (path.length() >= sizeof(S.sharePath) || user.length() >= sizeof(S.shareUser)) why = "The folder or user name is too long.";
  else if (pass.length() && pass.length() < 8) why = "A Wi-Fi password has at least 8 characters.";
  else if (path.length() && !share::parsePath(path.c_str(), t)) why = "Write the folder like //192.168.1.10/pod";
  else if (on && (!ssid.length() || !path.length())) why = "It needs the network's name and the shared folder.";
  if (why) { sendJson(String("{\"ok\":false,\"error\":\"") + why + "\"}"); return; }
  if (path != S.sharePath) logx::sentClear = true;               // another folder: every log goes there
  // an empty password box means "keep the one it has", unless the name it goes with changed
  if (pass.length()) strlcpy(S.homePass, pass.c_str(), sizeof(S.homePass)); else if (ssid != S.homeSsid) S.homePass[0] = 0;
  if (spass.length()) strlcpy(S.sharePass, spass.c_str(), sizeof(S.sharePass)); else if (user != S.shareUser) S.sharePass[0] = 0;
  strlcpy(S.homeSsid, ssid.c_str(), sizeof(S.homeSsid));
  strlcpy(S.sharePath, path.c_str(), sizeof(S.sharePath)); strlcpy(S.shareUser, user.c_str(), sizeof(S.shareUser));
  S.homeOn = on; S.autoUpd = argb("autoUpd", S.autoUpd);
  settingsSaveHome(prefs);
  home::changed = true;
  Serial.println(F("[web] home Wi-Fi settings saved"));
  sendJson("{\"ok\":true}");
}
static void homeStep() {                         // what the car and the pod are doing, for home::step
  static uint32_t last = 0;
  if (millis() - last < 50) return;
  last = millis();
  guard::Home h = {};
  h.speedFresh = obd::fresh(obd::F_KMH, 3000); h.kmh = obd::val[obd::F_KMH]; h.obd = obd::state == obd::S_RUN;
  h.inUse = usedAt && millis() - usedAt < 60000 && WiFi.softAPgetStationNum() > 0;
  h.busy = updating || obd::dampOn || obd::dampReq || obd::scanMode != obd::SC_IDLE;
  h.freeKB = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
  home::step(h);
}

static void task(void *) {
  for (;;) { server.handleClient(); home::fwStep(); homeStep(); vTaskDelay(pdMS_TO_TICKS(3)); }
}

static void begin() {
  if (!S.wifiOn) { Serial.println(F("[web] Wi-Fi off (setting)")); return; }
  Serial.printf("[web] starting Wi-Fi: %u KB internal RAM free, largest block %u KB\n",
                (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024), (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
  bool apOk = false;
  WiFi.persistent(false);                            // the settings are kept in Preferences: the library needn't write its own copy to the flash
  WiFi.setHostname("s5pod");
  for (int tryN = 1; tryN <= 3 && !apOk; tryN++) {  // a failed start is retried (it has failed for lack of memory)
    apOk = WiFi.mode(WIFI_AP) && WiFi.softAP(S.apSsid, S.apPass);
    if (!apOk) { Serial.printf("[web] Wi-Fi access point didn't start (try %d of 3)\n", tryN); WiFi.mode(WIFI_OFF); delay(1500); }
  }
  if (!apOk) { failed = true; Serial.println(F("[web] Wi-Fi off: the access point wouldn't start")); return; }
  WiFi.setSleep(false);
  MDNS.begin("s5pod");
  server.on("/", HTTP_GET, hRoot);
  server.on("/api/live", HTTP_GET, hLive);
  server.on("/api/settings", HTTP_GET, hSettingsGet);
  server.on("/api/settings", HTTP_POST, hSettingsPost);
  server.on("/api/cmd", HTTP_POST, hCmd);
  server.on("/api/logs", HTTP_GET, hLogs);
  server.on("/api/logdel", HTTP_POST, hLogDel);
  server.on("/log", HTTP_GET, hLogGet);
  server.on("/api/obd", HTTP_GET, hObd);
  server.on("/api/obdcmd", HTTP_POST, hObdCmd);
  server.on("/api/update", HTTP_POST, hUpdateDone, hUpdateChunk);
  server.on("/api/pulls", HTTP_GET, hPulls);
  server.on("/api/runs", HTTP_GET, hRuns);
  server.on("/health.bin", HTTP_GET, hHealthBin);
  server.on("/cats.bin", HTTP_GET, hCatsBin);
  server.on("/api/selftest", HTTP_GET, hSelfGet);
  server.on("/api/selftest", HTTP_POST, hSelfPost);
  server.on("/api/health", HTTP_POST, hHealthPost);
  server.on("/api/scan", HTTP_GET, hScanGet);
  server.on("/api/scan", HTTP_POST, hScanPost);
  server.on("/scan.csv", HTTP_GET, hScanCsv);
  server.on("/api/time", HTTP_POST, hTime);
  server.on("/api/svc", HTTP_GET, hSvcGet);
  server.on("/api/dtc", HTTP_GET, hDtcGet);
  server.on("/api/dtc", HTTP_POST, hDtcPost);
  server.on("/api/svc", HTTP_POST, hSvcPost);
  server.on("/api/cel", HTTP_GET, hCelGet);
  server.on("/api/cel", HTTP_POST, hCelPost);
  server.on("/api/damper", HTTP_GET, hDampGet);
  server.on("/api/damper", HTTP_POST, hDampPost);
  server.on("/damper.csv", HTTP_GET, hDampCsv);
  server.on("/api/home", HTTP_GET, hHomeGet);
  server.on("/api/home", HTTP_POST, hHomePost);
  const char *hdrs[] = {"X-Size"};
  server.collectHeaders(hdrs, 1);
  server.onNotFound([] { server.send(404, "text/plain", "Not here. Open http://192.168.4.1/"); });
  server.begin();
  MDNS.addService("http", "tcp", 80);
  if (xTaskCreatePinnedToCore(task, "web", 8192, nullptr, 1, nullptr, 0) != pdPASS) {
    failed = true; Serial.println(F("[web] no memory for the web server task: the page won't load")); return;
  }
  up = true;
  Serial.printf("[web] Wi-Fi \"%s\" up, open http://%s/ or http://s5pod.local/ (internal RAM now %u KB free)\n", S.apSsid,
                WiFi.softAPIP().toString().c_str(), (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
}

}  // namespace web
