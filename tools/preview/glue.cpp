// Thin C API around gauge_render.h for the browser preview (compiled to wasm)
// and for tools/preview/native_test.cpp (compiled natively to render PNGs).
#include "../../firmware/S5GaugePod_Test/gauge_render.h"
using namespace gr;

static uint16_t FB[W * H];
static uint16_t FACES[2][P_COUNT][W * H];     // [day/night][page], like the firmware's PSRAM cache
static bool     faceOk[2][P_COUNT];
static bool     night = false;
static Cfg      cfg;
static Data     dat;
static char     statusBuf[64], toastBuf[64];
static float    demoOut[8];
static uint8_t  sysOrder[SI_COUNT] = {SI_BATTERY, SI_PEAK, SI_TIMING, SI_MAXIAT};
static SysAlertState alertState;

extern "C" {

#ifdef __wasm__
void *memcpy(void *d, const void *s, __SIZE_TYPE__ n) { char *a = (char *)d; const char *b = (const char *)s; while (n--) *a++ = *b++; return d; }
void *memset(void *d, int c, __SIZE_TYPE__ n) { char *a = (char *)d; while (n--) *a++ = (char)c; return d; }
#endif

uint16_t *g_fb() { return FB; }
char *g_status() { return statusBuf; }
char *g_toast() { return toastBuf; }

static void dirty(int page) { faceOk[0][page] = faceOk[1][page] = false; }
void g_cfg(float redPsi, float shiftRpm, float redlineRpm, int telltale, int digital) {
  if (redPsi != cfg.redPsi) { dirty(P_BOOST); dirty(P_OVERVIEW); }
  if (shiftRpm != cfg.shiftRpm || redlineRpm != cfg.redlineRpm) { dirty(P_ENGINE); dirty(P_OVERVIEW); }
  cfg.redPsi = redPsi; cfg.shiftRpm = shiftRpm; cfg.redlineRpm = redlineRpm;
  cfg.telltale = telltale != 0; cfg.digital = digital != 0;
}
void g_theme(int dark) { night = dark != 0; }

void g_set(float boost, float peak, int obd, float rpm, float thr, float iatF, float cltF, float oilF, float batV,
           float timing, float maxIat, float maxRpm, int statusWarn, float toastA, float dotsA) {
  dat.boost = boost; dat.boostText = boost; dat.peak = peak; dat.obd = obd != 0;
  dat.rpm = rpm; dat.thr = thr; dat.iatF = iatF; dat.cltF = cltF; dat.oilF = oilF; dat.batV = batV;
  dat.timing = timing; dat.maxIat = maxIat; dat.maxRpm = maxRpm;
  dat.status = statusBuf; dat.statusWarn = statusWarn != 0;
  dat.toast = toastBuf; dat.toastA = toastA; dat.dotsA = dotsA;
  dat.sysOrder = sysOrder;
}

// Once per frame (like renderFrame() in the .ino), after g_set and before g_render
void g_tick(float nowMs) { dat.sysAlert = sysAlert(alertState, cfg, dat, nowMs); }

void g_render(int page, float nowMs) {
  if (page < 0 || page >= P_COUNT) page = 0;
  int t = night ? 1 : 0;
  setTheme(night);
  if (!faceOk[t][page]) { target(FACES[t][page]); renderStatic(page, cfg); faceOk[t][page] = true; }
  uint16_t *s = FACES[t][page];
  target(FB);
  beginFrame(s, true);                         // same path as the firmware (full copy)
  renderDynamic(page, cfg, dat, nowMs);
  int16_t runs[16][2];
  endFrame(runs, 16);
}

// System page: tap at screen coords (0..465); returns 1 if an item was swapped in
int g_sys_tap(float x, float y) { return systemTap(sysOrder, x, y, dat.sysAlert) ? 1 : 0; }
uint8_t *g_sys_order() { return sysOrder; }

void g_splash(float fade, int warn) { target(FB); renderSplash(fade, statusBuf, warn != 0); }
void g_blank() { for (int i = 0; i < W * H; i++) FB[i] = 0; }

// demo drive cycle -> boost, rpm, thr, iatF, cltF, batV, timing, oilF
float *g_demo(float tSec) {
  Data d; demo(tSec, d);
  demoOut[0] = d.boost; demoOut[1] = d.rpm; demoOut[2] = d.thr; demoOut[3] = d.iatF;
  demoOut[4] = d.cltF; demoOut[5] = d.batV; demoOut[6] = d.timing; demoOut[7] = d.oilF;
  return demoOut;
}

float g_sweep(float s) { return sweep(s); }

// New pages (G-force, Perf) and the gear chip. drive = 1: everything from the demo cycle.
// drive = 0 (manual sliders): lat/lon/gear from the sliders, a trail built from the last
// 40 calls, results and per-gear peaks from the demo. obd = 0: no gear, timer can't arm.
static float trailBuf[2 * 40];
static int   trailN = 0;
void g_extra(int drive, float tSec, float lat, float lon, int gear, int gcal, int obd) {
  Data dd; demo(tSec, dd);
  dat.gTrail = dd.gTrail; dat.gTrailN = dd.gTrailN;
  dat.gPkL = dd.gPkL; dat.gPkR = dd.gPkR; dat.gPkAcc = dd.gPkAcc; dat.gPkBrk = dd.gPkBrk;
  dat.runState = dd.runState; dat.runT060 = dd.runT060; dat.runT6130 = dd.runT6130; dat.runTQm = dd.runTQm; dat.runMph = dd.runMph;
  dat.t060 = dd.t060; dat.t60130 = dd.t60130; dat.tQm = dd.tQm; dat.qmMph = dd.qmMph;
  dat.b060 = dd.b060; dat.b60130 = dd.b60130; dat.bQm = dd.bQm; dat.gearPeak = dd.gearPeak;
  dat.gLat = dd.gLat; dat.gLon = dd.gLon; dat.gear = dd.gear; dat.gCal = gcal;
  dat.trans = dd.trans; dat.driveMode = dd.driveMode;               // gear chip: S tab, DYNAMIC under it
  if (!drive) {
    dat.gLat = lat; dat.gLon = lon; dat.gear = gear; dat.runState = 0;
    if (trailN == 40) { for (int i = 0; i < 78; i++) trailBuf[i] = trailBuf[i + 2]; trailN--; }
    trailBuf[2 * trailN] = lat; trailBuf[2 * trailN + 1] = lon; trailN++;
    dat.gTrail = trailBuf; dat.gTrailN = trailN;
  } else trailN = 0;
  // Fuel / Heat / Last Pull pages: from the demo cycle (manual: the demo's values, rich/lean
  // following the boost slider); nothing without OBD
  dat.afr1 = dd.afr1; dat.afr2 = dd.afr2; dat.afrCmd = dd.afrCmd; dat.hpfp = dd.hpfp; dat.hpfpSet = dd.hpfpSet;
  dat.lpfp = dd.lpfp; dat.idc = dd.idc; dat.knock = dd.knock; dat.knockCyl = dd.knockCyl;
  dat.cat1F = dd.cat1F; dat.cat2F = dd.cat2F; dat.ambF = dd.ambF; dat.preF = dd.preF; dat.icPump = dd.icPump;
  dat.clutchF = dd.clutchF; dat.gbxF = dd.gbxF; dat.diffF = dd.diffF;
  dat.pull = dd.pull; dat.onBoost = dat.boost > 2;
  dat.tgtPsi = dat.boost > 1 ? minf(dat.boost + 3.4f, 17.8f) : NOV;
  if (!drive) { dat.afr1 = dat.onBoost ? 11.6f : 14.7f; dat.afr2 = dat.afr1 + 0.1f; dat.knock = 0; }
  if (!obd) {
    dat.gear = 0; dat.runState = 0; dat.trans = 0; dat.driveMode = 0;
    dat.afr1 = dat.afr2 = dat.afrCmd = dat.hpfp = dat.hpfpSet = dat.lpfp = dat.idc = dat.knock = NOV;
    dat.cat1F = dat.cat2F = dat.ambF = dat.preF = dat.icPump = NOV;
    dat.clutchF = dat.gbxF = dat.diffF = NOV;
    dat.tgtPsi = NOV;
  }
}
// A warning, as watch.h words it (0 = none): the big pop-up, then the banner. Quiet ones are banner only.
#define DEGF "\xc2\xb0" "F"
static const struct { const char *text, *title, *value, *unit, *note; bool red, quiet; } WARNS[] = {
  {"LOW SIDE FUEL 48 PSI", "LOW SIDE", "48", "PSI", "FUEL, USUALLY 75", false, false},
  {"FUEL PUMP 410 PSI", "FUEL PUMP", "410", "PSI", "AT IDLE, TARGET 530", false, false},
  {"HEAT SOAK 182" DEGF, "HEAT SOAK", "182", DEGF, "INTAKE", false, true},
  {"CHECK ENGINE LIGHT", "CHECK ENGINE", "", "", "1 CODE: SWIPE UP", false, false},
  {"INTAKE 152" DEGF, "INTAKE", "152", DEGF, "", false, false},
  {"COOLANT 232" DEGF, "COOLANT", "232", DEGF, "", true, false},
  {"KNOCK -4.5\xc2\xb0 CYL 2", "KNOCK", "-4.5", "\xc2\xb0", "CYLINDER 2", true, false},
  {"LEAN AFR 14.1 BANK 2", "LEAN", "14.1", "AFR", "TARGET 12.4, BANK 2", true, false},
  {"FUEL PUMP 1400 PSI", "FUEL PUMP", "1400", "PSI", "TARGET 2175", true, false},
  {"CAT 1 1860" DEGF, "CATALYST", "1860", DEGF, "BANK 1", true, false},
  {"BOOST FELL: BELT?", "BELT SLIP?", "", "", "", true, false},
};
void g_alert(int n, int big) {
  bool on = n >= 1 && n <= (int)(sizeof(WARNS) / sizeof(WARNS[0]));
  auto &w = WARNS[on ? n - 1 : 0];
  dat.alertText = on ? w.text : ""; dat.alertRed = on && w.red;
  dat.alertTitle = w.title; dat.alertValue = w.value; dat.alertUnit = w.unit; dat.alertNote = w.note;
  dat.alertBig = on && big && !w.quiet ? 1.0f : 0.0f; dat.alertPulse = 0;
}

// Home Wi-Fi: 0 none, 1 looking, 2 joining, 3 sending, 4 downloading, 5 all sent, 6 update ready, 7 failed, 8 park for the update.
// full: as after a drive (the whole screen); else the ring and capsule
void g_home(int n, float frac, int full) {
  static const struct { uint8_t kind; const char *big, *small, *note; } H[] = {
    {0, "", "", ""}, {HK_WIFI, "LOOKING", "FOR WI-FI", "KEEP THE KEY ON"}, {HK_WIFI, "JOINING", "HOME WI-FI", "KEEP THE KEY ON"},
    {HK_UP, "SENDING", "LOG 2 OF 5", "KEEP THE KEY ON"}, {HK_DOWN, "DOWNLOADING", "UPDATE 1.4.3", "KEEP THE KEY ON"},
    {HK_DONE, "OK TO TURN OFF", "LOGS SENT", ""}, {HK_DONE, "OK TO TURN OFF", "UPDATE 1.4.3 READY", ""},
    {HK_FAIL, "SHARE NOT REACHED", "NOTHING IS LOST", "SEE THE PHONE PAGE"}, {HK_PARK, "UPDATE", "1.4.3 FOUND", "PARK TO GET IT"}};
  if (n < 0 || n > 8) n = 0;
  dat.homeKind = H[n].kind; dat.homeBig = H[n].big; dat.homeSmall = H[n].small; dat.homeNote = H[n].note;
  dat.homeFrac = n == 3 || n == 4 ? frac : -1; dat.homeFull = full != 0;
}

// Warm-up page: the readings, the time and miles since the engine started, the outside temperature,
// the oil's estimated minutes to warm, and when everything got warm (NaN / NOV = not yet).
// g_render_warm draws it with the warm-up ring round the edge as the car does while the oil is
// cold (other pages here stay without it).
static const float warmMarks[5] = {170, 185, 150, 140, 100};
static int warmRingStep = 0;
void g_warm(float oil, float clt, float clu, float gbx, float dif, float secs, float mi, float amb, float eta, float doneS, float doneMi) {
  dat.obd = true; dat.oilF = oil; dat.cltF = clt; dat.clutchF = clu; dat.gbxF = gbx; dat.diffF = dif;
  dat.warmSecs = secs; dat.warmMi = mi; dat.ambF = amb; dat.warmEtaMin = eta; dat.warmDoneSecs = doneS; dat.warmDoneMi = doneMi;
  dat.warmMark = warmMarks;
  float x = (oil - (warmMarks[0] - WARM_SPAN_F)) / WARM_SPAN_F * COLD_STEPS;
  warmRingStep = oil >= warmMarks[0] ? 0 : x < 0 ? 1 : x >= COLD_STEPS ? COLD_STEPS : 1 + (int)x;
}
// Settings page (swipe up on the car): the menu (view 0) or the trouble codes (view 1), with sample codes
static const SetDtc demoCodes[3] = {{0x0302, 0, 0}, {0x0171, 1, 0}, {0x0730, 0, 1}};
// view: 0 the menu, 1 the codes, 2 the clear question, 3 cleared and checked, 4 cleared but one came back
void g_settings(int view) {
  dat.setView = (uint8_t)(view > 3 ? 3 : view); dat.setObd = "CONNECTED"; dat.setObdTone = 1; dat.setWarm = true; { bool w = dat.homeKind && dat.homeKind < HK_DONE; dat.setHome = w ? "WORKING" : "SYNC NOW"; dat.setHomeTone = !w; }
  dat.setDtcN = 3; dat.setDtc = demoCodes; dat.setDtcState = 2; dat.setDtcMsg = "3 codes";
  if (view == 3) { dat.setDtcN = 0; dat.setDtcState = 5; dat.setDtcMsg = "cleared, checked: no codes"; }
  if (view == 4) { dat.setDtcN = 1; dat.setDtcState = 8; dat.setDtcMsg = "1 code came back"; }
  dat.setInfo = "WI-FI S5POD \302\267 FIRMWARE 1.4.2";
}
static uint16_t WFACE[W * H];
static int wfaceKey = -1;
void g_render_warm(float nowMs) {
  int key = (night ? 16 : 0) + warmRingStep;
  setTheme(night);
  if (key != wfaceKey) {
    target(WFACE); coldRing = warmRingStep; renderStatic(P_WARM, cfg); coldRing = 0;
    wfaceKey = key;
  }
  target(FB);
  beginFrame(WFACE, true);
  renderDynamic(P_WARM, cfg, dat, nowMs);
  int16_t runs[16][2];
  endFrame(runs, 16);
}

}  // extern "C"
