// =====================================================================
//  S5 Gauge Pod - CSV drive logs, on the microSD card or the internal flash
//
//  Where: the microSD card if one is in the slot (FAT32; 1-bit SDMMC on GPIO 41 CLK,
//  39 CMD, 40 D0, with 38 = D3 held high, as Waveshare's own demo), otherwise the FFat partition in the ESP32's
//  flash (9.9 MB with the "16M Flash (3MB APP/9.9MB FATFS)" partition scheme). The card is
//  looked for at boot and again at the start of each drive. If it stops answering mid-drive
//  the log carries on in the internal flash.
//
//  The sketch calls logx::sample() at S.logHz from the UI loop. Lines go into a 64 KB
//  PSRAM buffer; a low-priority task on core 0 does everything that touches storage
//  (creating files, writing, saving, deleting old drives), so the UI loop never waits on it.
//
//  Internal flash needs care over WHEN it's written: while the flash is erased or written the
//  ESP32 stops BOTH cores from reading PSRAM and flash, where the frame buffers and most of
//  the code live, so everything freezes for that moment. So on the internal flash:
//    - data goes out only in whole 4 KB sectors, lined up with the sectors (one erase each,
//      about every 4 s at 10 Hz: a short hitch while cruising)
//    - nothing is written while boosting or on the throttle (the buffer holds about a
//      minute), unless the buffer is nearly full
//    - the file is saved (size and table) every 60 s and as soon as the engine stops; while the
//      car stands still, every 4 s (the pod loses power with the ignition, and a short hitch at a
//      standstill doesn't show, so a drive loses its last few seconds instead of up to a minute)
//  The SD card is a separate chip on its own bus: writing it freezes nothing, so it's
//  written whenever a sector's worth is ready and saved every 10 s (every 2 s standing still).
//  Space is checked during the drive too (every 30 s): under 600 KB free, the oldest drives go.
//  The internal flash is never formatted on its own once it has worked: a failed mount leaves it
//  alone (the health history lives there) and the Logs tab offers to format it.
//
//  Either way the file is saved as soon as the engine stops (the pod may lose power with
//  the ignition). One file per drive: log_0001.csv, log_0002.csv ... numbered across both
//  places. A drive ends after 15 s of engine off, or with "Stop this log" (the next one then
//  starts at the next engine start). When free space drops under 1.5 MB the oldest drives
//  in that place are deleted.
//
//  Directory listings read names only and never open the files: opening the file that's
//  being written fails, and that used to end the listing early, so no log ever showed up.
// =====================================================================
#pragma once
#include <FFat.h>
#include <SD_MMC.h>
#include <freertos/stream_buffer.h>
#include <vector>
#include <algorithm>
#include "drive_sum.h"
#ifndef LOGX_FAKE_FS
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#endif

namespace logx {

static const size_t   BUF = 65536, SECTOR = 4096, FORCE_AT = 49152;
static const int      SD_CLK = 41, SD_CMD = 39, SD_D0 = 40, SD_D3 = 38;   // D3 is the card's CS line

// ---------------------------------------------------------------- the two places
struct Store {
  const char *id, *mount, *label;
  fs::FS     *fs;
  bool        sd, ok;
};
static Store flash = {"flash", "/ffat",   "internal flash", &FFat,   false, false};
static Store card  = {"sd",    "/sdcard", "SD card",        &SD_MMC, true,  false};
static Store *cur  = nullptr;                    // where the open file is
static Store *storeById(const String &id) { return id == "sd" ? &card : &flash; }

static uint64_t totalOf(const Store &s) { return !s.ok ? 0 : s.sd ? SD_MMC.totalBytes() : (uint64_t)FFat.totalBytes(); }
static uint64_t usedOf(const Store &s)  { return !s.ok ? 0 : s.sd ? SD_MMC.usedBytes()  : (uint64_t)FFat.usedBytes(); }
static uint64_t freeOf(const Store &s)  { return totalOf(s) - usedOf(s); }

// Free space, refreshed by the log task (asking the card can take a while: the web page and
// the UI loop read these instead)
static volatile uint32_t freeKB[2] = {0, 0};     // [0] flash, [1] card
static void refreshFree() { freeKB[0] = (uint32_t)(freeOf(flash) >> 10); freeKB[1] = (uint32_t)(freeOf(card) >> 10); }

static bool mountCard() {
  SD_MMC.end();
#ifndef LOGX_FAKE_FS
  pinMode(SD_D3, OUTPUT); digitalWrite(SD_D3, HIGH);   // held high: the card starts in SD mode, not SPI
#endif
  card.ok = SD_MMC.setPins(SD_CLK, SD_CMD, SD_D0) && SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT, 5);
  refreshFree();
  if (card.ok) Serial.printf("[log] SD card: %lu MB, %lu MB free\n", (unsigned long)(totalOf(card) >> 20), (unsigned long)(freeKB[1] >> 10));
  return card.ok;
}

// ---------------------------------------------------------------- state
static bool     fsOk = false;                    // somewhere to log to
static volatile bool open = false;               // a file is open (log task)
static char     curName[24] = "";                // "/log_0001.csv"
static volatile uint32_t curBytes = 0, dropped = 0, writes = 0, worstWriteMs = 0;
static char     lastErr[64] = "";
static StreamBufferHandle_t sb = nullptr;
static File     f;

// UI loop -> log task
static volatile bool openReq = false, closeReq = false, syncReq = false, busy = false;
// UI loop only
static volatile bool active = false;             // this drive is being logged
static volatile bool held = false;               // stopped by hand: wait for the engine to stop first
static volatile bool parked = false;             // the car is standing still (set by the sketch): save often
static volatile bool flashBad = false;           // the internal flash was there before but didn't mount (not formatted)
static bool     wasOn = false;
static uint32_t lastActive = 0;

static void err(const char *m) { strlcpy(lastErr, m, sizeof(lastErr)); Serial.printf("[log] %s\n", m); }

// ---------------------------------------------------------------- listing (names only)
static uint32_t logNum(String n) {               // "log_0007.csv" -> 7, anything else 0
  n.toLowerCase();
  return (n.startsWith("log_") && n.endsWith(".csv")) ? (uint32_t)n.substring(4, n.length() - 4).toInt() : 0;
}
static uint32_t fileSize(const Store &s, const String &name) {
  if (open && cur == &s && name == String(curName + 1)) return curBytes;   // the one being written
#ifdef LOGX_FAKE_FS
  return fakeFileSize(s.fs, "/" + name);
#else
  struct stat st;
  String full = String(s.mount) + "/" + name;
  return stat(full.c_str(), &st) == 0 ? (uint32_t)st.st_size : 0;
#endif
}
// When the file was last written (epoch s, UTC; 0 = not known). The FAT file system stamps each write
// with the system clock, which the pod sets from its RTC, the phone or the car's clock, so a saved log
// carries the time its drive ended. Before the clock is set the stamp is 1980: reported as 0.
static uint32_t fileTime(const Store &s, const String &name) {
#ifdef LOGX_FAKE_FS
  (void)s; (void)name; return 0;
#else
  struct stat st;
  String full = String(s.mount) + "/" + name;
  if (stat(full.c_str(), &st) != 0) return 0;
  return st.st_mtime > 1577836800 ? (uint32_t)st.st_mtime : 0;   // after 2020: a real date
#endif
}
static bool fileExists(const Store &s, const String &name) {
#ifdef LOGX_FAKE_FS
  return fakeFileExists(s.fs, "/" + name);
#else
  struct stat st;
  String full = String(s.mount) + "/" + name;
  return stat(full.c_str(), &st) == 0;
#endif
}
static String logName(uint32_t k) { char b[20]; snprintf(b, sizeof(b), "log_%04lu.csv", (unsigned long)k); return String(b); }
static uint32_t nextN = 1;
static const uint32_t PROBE = 400;               // numbers checked by name below nextN (see forEachLog)

// cb(name, number, size) for every log file in a place
// Two ways, merged: reading the folder, and checking the recent numbers by name. On this board
// the older builds' folder listings came back empty while the files were there (opening each
// entry failed), so the names are checked directly too.
template <class F> static void forEachLog(Store &s, F cb) {
  if (!s.ok) return;
  uint8_t seen[(PROBE + 7) / 8];                  // on the stack: the web page and the log task both list
  memset(seen, 0, sizeof(seen));
  uint32_t lo = nextN > PROBE ? nextN - PROBE : 1;
  File root = s.fs->open("/");
  if (root) {
    for (int guard = 0; guard < 5000; guard++) {
      bool dir = false;
      String p = root.getNextFileName(&dir);
      if (!p.length()) break;
      if (dir) continue;
      String n = p.substring(p.lastIndexOf('/') + 1);
      uint32_t k = logNum(n);
      if (!k) continue;
      if (k >= lo && k < lo + PROBE) seen[(k - lo) >> 3] |= 1 << ((k - lo) & 7);
      cb(n, k, fileSize(s, n));
    }
  }
  for (uint32_t k = lo; k < nextN && k < lo + PROBE; k++) {
    if (seen[(k - lo) >> 3] & (1 << ((k - lo) & 7))) continue;
    String n = logName(k);
    if (fileExists(s, n)) cb(n, k, fileSize(s, n));
  }
}
static bool isRecording(const Store &s, const String &name) { return (open || openReq) && cur == &s && name == String(curName + 1); }

static void cleanup(Store &s) {
  for (int guard = 0; guard < 200 && freeOf(s) < 1500000; guard++) {
    String oldest; uint32_t oldestN = 0xFFFFFFFF;
    forEachLog(s, [&](const String &n, uint32_t k, uint32_t) { if (k < oldestN && !isRecording(s, n)) { oldestN = k; oldest = n; } });
    if (!oldest.length()) break;
    s.fs->remove("/" + oldest);
    Serial.printf("[log] %s low on space: deleted %s\n", s.label, oldest.c_str());
  }
}

// ---------------------------------------------------------------- writing (log task)
static const char *HEADER =
  "ms,psi,peak_psi,vsig_V,rpm,throttle_pct,intake_F,coolant_F,oil_F,battery_V,timing_deg,map_kPa,baro_kPa,speed_kmh,page,lat_g,lon_g,map_target_kPa,knock_deg,knock_cyl,gear,pedal_pct,bypass_deg,"
  "hpfp_psi,hpfp_target_psi,lpfp_psi,afr_bank1,afr_bank2,afr_target,cat1_F,cat2_F,ambient_F,precharger_F,ic_pump_pct,injector_duty_pct,boost_source,trans,drive_mode,gbx_1259_F,gbx_125A_F,gbx_125B_F,diff_1306_F,diff_1307_F,o2_b1s2_V,o2_b2s2_V,brake,obd_rate,gbx_1035,gbx_1026,misfire_c1,misfire_c2,misfire_c3,misfire_c4,misfire_c5,misfire_c6,warning\n";

static volatile bool reopen = false;             // the card failed mid-drive: carry on in the flash

static void writeOut(const uint8_t *d, size_t n) {
  if (!open || !n) return;
  uint32_t t = millis();
  size_t w = f.write(d, n);
  t = millis() - t;
  if (t > worstWriteMs) worstWriteMs = t;
  writes = writes + 1;
  curBytes = curBytes + w;
  if (w != n) {
    f.close(); open = false;
    if (cur && cur->sd) { err("SD card write failed - carrying on in the internal flash"); card.ok = false; reopen = true; }
    else err("write failed (storage full?) - log closed");
  }
}

static uint32_t lastSync = 0;
static bool     unsynced = false;
static uint32_t savedBytes = 0;                  // how much of the open file is saved (what a second reader can see)
static void saveNow() { f.flush(); unsynced = false; lastSync = millis(); savedBytes = curBytes; }
static uint32_t lastCardTry = 0;

static void startFile() {
  // the SD card if there is one (looked for again at each new drive), else the internal flash
  if (!card.ok && !reopen && (lastCardTry == 0 || millis() - lastCardTry > 30000)) { lastCardTry = millis(); mountCard(); }
  reopen = false;
  cur = card.ok ? &card : (flash.ok ? &flash : nullptr);
  if (!cur) { err("no SD card and no internal log storage"); return; }
  cleanup(*cur);
  // never write over an older log, whatever the folder listing said
  for (int guard = 0; guard < 1000 && (fileExists(card, logName(nextN)) || fileExists(flash, logName(nextN))); guard++) nextN++;
  snprintf(curName, sizeof(curName), "/log_%04lu.csv", (unsigned long)nextN++);
  f = cur->fs->open(curName, FILE_WRITE);
  if (!f) {
    if (cur->sd) { card.ok = false; err("couldn't create the log on the SD card - using the internal flash"); startFile(); return; }
    err("couldn't create the log file"); curName[0] = 0; return;
  }
  open = true; curBytes = 0; savedBytes = 0; dropped = 0; lastErr[0] = 0;
  writeOut((const uint8_t *)HEADER, strlen(HEADER));   // stays in the file buffer until the first sector
  refreshFree();
  Serial.printf("[log] recording %s on the %s\n", curName + 1, cur->label);
  lastSync = millis(); unsynced = true;
}

// ---------------------------------------------------------------- drive summaries (Logs tab)
// One line per finished drive in drives.idx next to the logs (see drive_sum.h). The log task fills
// in one missing drive every few seconds while it's idle, newest first.
static const char *IDX_NAME = "drives.idx";
static const int IDX_MAX_LINES = 600;
static const int IDX_CAP = 1000;                 // names read back from the index (PSRAM table)
static const int SUM_LINE = 1024;
#ifndef LOGX_FAKE_FS
static String idxPath(const Store &s) { return String(s.mount) + "/" + IDX_NAME; }
// every line of a store's index: cb(name, summary)
template <class F> static void forEachSum(const Store &s, F cb) {
  if (!s.ok) return;
  FILE *f = fopen(idxPath(s).c_str(), "r");
  if (!f) return;
  char l[160], nm[24]; dsum::Sum x;
  while (fgets(l, sizeof(l), f)) if (dsum::parse(l, nm, sizeof(nm), x)) cb(nm, x);
  fclose(f);
}
// summarize one log that isn't in the index yet; true if it did (so one file per call)
static bool sumOne(Store &s) {
  if (!s.ok) return false;
  // PSRAM, allocated once: this runs every 5 s, and 1.1's list of Strings and 1 KB line buffer
  // came out of the internal RAM the Wi-Fi needs
  static char (*have)[24] = (char (*)[24])ps_malloc(24 * IDX_CAP);
  static char *l = (char *)ps_malloc(SUM_LINE);
  static bool full = false;
  if (!have || !l || full) return false;
  int lines = 0;
  forEachSum(s, [&](const char *nm, const dsum::Sum &) { if (lines < IDX_CAP) strlcpy(have[lines], nm, 24); lines++; });
  if (lines > IDX_CAP) { full = true; Serial.println(F("[log] drive summaries: index full, no more for now")); return false; }
  String pick; uint32_t pickK = 0;
  forEachLog(s, [&](const String &n, uint32_t k, uint32_t) {
    if (isRecording(s, n) || k <= pickK) return;
    for (int i = 0; i < lines; i++) if (n == have[i]) return;
    pick = n; pickK = k;
  });
  if (!pickK) return false;
  dsum::Acc a;
  FILE *f = fopen((String(s.mount) + "/" + pick).c_str(), "r");
  if (!f) return false;
  while (fgets(l, SUM_LINE, f)) dsum::line(a, l);
  fclose(f);
  dsum::Sum x = dsum::finish(a);
  char out[160]; dsum::format(pick.c_str(), x, out, sizeof(out));
  if (lines >= IDX_MAX_LINES) {                    // keep it short: only drives whose logs are still there
    String tmp = idxPath(s) + ".tmp";
    FILE *in = fopen(idxPath(s).c_str(), "r"), *o = fopen(tmp.c_str(), "w");
    if (in && o) {
      char nm[24]; dsum::Sum y;
      while (fgets(l, SUM_LINE, in)) if (dsum::parse(l, nm, sizeof(nm), y) && fileExists(s, String(nm))) fputs(l, o);
    }
    if (in) fclose(in);
    if (o) { fclose(o); remove(idxPath(s).c_str()); rename(tmp.c_str(), idxPath(s).c_str()); }
  }
  FILE *o = fopen(idxPath(s).c_str(), "a");
  if (!o) return false;
  fputs(out, o); fclose(o);
  Serial.printf("[log] summed up %s: %s", pick.c_str(), out);
  return true;
}
#else
template <class F> static void forEachSum(const Store &, F) {}
static bool sumOne(Store &) { return false; }
#endif

// ---------------------------------------------------------------- reading for the home upload (home_link.h)
// The upload runs in a task whose stack is in PSRAM, which mustn't touch the flash, so it asks the log
// task for everything: the list of logs, pieces of a log, and noting that one has been sent.
struct Ent { uint32_t k, size; bool sd, rec; };   // size = what's saved, for the one being recorded
static const int ENT_MAX = 1000;
static Ent *ents = nullptr;                      // the last list, newest first (PSRAM)
static int  entN = 0;
enum { J_NONE, J_LIST, J_READ, J_SENT };
static volatile uint8_t job = J_NONE;
static struct { uint32_t k, off; bool sd; uint8_t *buf; int n, got; } jb;
static volatile bool sentClear = false;          // another share: everything counts as not sent

// Logs already on the share: number and size, so ones moved away there aren't sent again
struct Sent { uint32_t k, size; };
static Sent *sentTab = nullptr;
static int  sentN = 0;
static const char *SENT_NAME = "/sent.bin";
static bool wasSent(uint32_t k, uint32_t size) {
  for (int i = sentN - 1; i >= 0; i--) if (sentTab[i].k == k) return sentTab[i].size == size;
  return false;
}
#ifndef LOGX_FAKE_FS
static void sentLoad() {
  if (!sentTab || !flash.ok) return;
  FILE *q = fopen((String(flash.mount) + SENT_NAME).c_str(), "r");
  if (!q) return;
  sentN = (int)fread(sentTab, sizeof(Sent), ENT_MAX, q);
  fclose(q);
}
static void sentWrite(bool all) {
  if (!flash.ok) return;
  FILE *q = fopen((String(flash.mount) + SENT_NAME).c_str(), all ? "w" : "a");
  if (!q) return;
  if (all) fwrite(sentTab, sizeof(Sent), sentN, q); else fwrite(&sentTab[sentN - 1], sizeof(Sent), 1, q);
  fclose(q);
}
static int readAt(const Store &s, const String &name, uint32_t off, uint8_t *b, int n) {
  int fd = ::open((String(s.mount) + "/" + name).c_str(), O_RDONLY);   // straight into b: no 4 KB buffer from the internal RAM
  if (fd < 0) return -1;
  int got = ::lseek(fd, (off_t)off, SEEK_SET) == (off_t)off ? (int)::read(fd, b, n) : -1;
  ::close(fd);
  return got;
}
#else
static void sentLoad() {}
static void sentWrite(bool) {}
static int readAt(const Store &s, const String &name, uint32_t off, uint8_t *b, int n) { return fakeReadAt(s.fs, "/" + name, off, b, n); }
#endif
static void markSent(uint32_t k, uint32_t size) {
  if (!sentTab || wasSent(k, size)) return;
  bool all = false;
  if (sentN >= ENT_MAX) { memmove(sentTab, sentTab + ENT_MAX / 2, sizeof(Sent) * (ENT_MAX - ENT_MAX / 2)); sentN = ENT_MAX - ENT_MAX / 2; all = true; }
  sentTab[sentN++] = {k, size};
  sentWrite(all);
}
static void jobStep() {                          // log task
  if (sentClear) { sentClear = false; sentN = 0; sentWrite(true); }
  if (job == J_NONE) return;
  if (job == J_LIST) {
    if (open && unsynced && (!busy || cur->sd)) saveNow();   // so what's sent is up to date
    entN = 0;
    for (Store *st : {&card, &flash}) forEachLog(*st, [&](const String &n, uint32_t k, uint32_t size) {
      if (entN >= ENT_MAX) return;
      bool rec = isRecording(*st, n);
      ents[entN++] = {k, rec ? savedBytes : size, st->sd, rec};
    });
    std::sort(ents, ents + entN, [](const Ent &a, const Ent &b) { return a.k > b.k; });
    jb.got = entN;
  } else if (job == J_READ) {
    Store &st = jb.sd ? card : flash;
    String n = logName(jb.k);
    jb.got = st.ok ? readAt(st, n, jb.off, jb.buf, jb.n) : -1;
    if (jb.got < 0 && open && isRecording(st, n) && (!busy || st.sd)) {
      // couldn't be opened a second time while it's being written: close it, read, and carry on where it was
      saveNow(); f.close();
      jb.got = readAt(st, n, jb.off, jb.buf, jb.n);
      f = st.fs->open(curName, FILE_APPEND);
      if (!f) { open = false; reopen = true; err("couldn't reopen the log: carrying on in a new one"); }
    }
  } else if (job == J_SENT) markSent(jb.k, jb.n);
  job = J_NONE;
}
#ifndef LOGX_FAKE_FS
static TaskHandle_t logTask = nullptr;
static SemaphoreHandle_t jobDone = nullptr;
// (upload task) Hand the log task a job and wait for it: -1 if it's stuck
static int ask(uint8_t kind, uint32_t k = 0, bool sd = false, uint32_t off = 0, uint8_t *buf = nullptr, int n = 0) {
  if (!logTask || !ents || !sentTab) return -1;
  for (int i = 0; job != J_NONE; i++) { if (i > 100) return -1; vTaskDelay(pdMS_TO_TICKS(50)); }   // one that timed out before
  xSemaphoreTake(jobDone, 0);
  jb.k = k; jb.sd = sd; jb.off = off; jb.buf = buf; jb.n = n; jb.got = -1;
  job = kind;
  xTaskNotifyGive(logTask);
  return xSemaphoreTake(jobDone, pdMS_TO_TICKS(8000)) == pdTRUE ? jb.got : -1;
}
#endif

// One pass of the log task (every 100 ms). Split out so tools/log_test.cpp can drive it.
static void taskStep() {
  static uint8_t chunk[SECTOR];
  // Space during the drive: the clean-up at the start of a log only makes 1.5 MB of room (about 20
  // minutes), so a longer drive used to fill the internal flash and stop logging. Not while boosting
  // on the internal flash (deleting writes to it).
  static uint32_t lastSpace = 0;
  if (open && cur && (cur->sd || !busy) && millis() - lastSpace > 30000) {
    lastSpace = millis();
    if (freeOf(*cur) < 600000) { cleanup(*cur); refreshFree(); }
  }
  // drive summaries: one missing drive every 5 s, never writing to the internal flash on boost
  static uint32_t lastSum = 0;
  if (fsOk && !openReq && !closeReq && millis() - lastSum > 5000) {
    lastSum = millis();
    for (Store *st : {&card, &flash}) if (st->ok && (st->sd || !busy) && sumOne(*st)) break;
  }
  for (int pass = 0; pass < 32; pass++) {          // "continue" = go round again straight away
    bool closing = closeReq, syncing = syncReq || closing;
    if ((openReq || reopen) && !closing) { openReq = false; startFile(); }
    bool sd = cur && cur->sd;
    size_t avail = xStreamBufferBytesAvailable(sb);
    // a whole sector, lined up (the first one is short by the header). The internal flash
    // waits while boosting; the SD card doesn't need to.
    size_t room = SECTOR - (curBytes % SECTOR);
    if (open && avail >= room && (sd || !busy || avail >= FORCE_AT || syncing)) {
      writeOut(chunk, xStreamBufferReceive(sb, chunk, room, 0));
      unsynced = true;
      continue;
    }
    if (syncing) {                                  // engine stopped or log closing: the rest out now
      size_t n;
      while ((n = xStreamBufferReceive(sb, chunk, sizeof(chunk), 0)) > 0) writeOut(chunk, n);
      if (open) saveNow();
      syncReq = false;
      if (closing) {
        if (open) { f.close(); open = false; Serial.printf("[log] saved %s, %lu KB\n", curName + 1, (unsigned long)(curBytes / 1024)); }
        refreshFree();
        curName[0] = 0;
        openReq = false; reopen = false;            // stopped before it even opened
        closeReq = false;
      }
      continue;
    }
    if (open && unsynced && (sd || !busy) && millis() - lastSync > (sd ? (parked ? 2000u : 10000u) : (parked ? 4000u : 60000u))) {
      saveNow();
    }
    return;
  }
}
static void task(void *) {
  lastSync = millis();
#ifndef LOGX_FAKE_FS
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));  // every 100 ms, or straight away for the upload
    bool had = job != J_NONE;
    taskStep(); jobStep();
    if (had && job == J_NONE) xSemaphoreGive(jobDone);
  }
#endif
}

// Highest log number in both places, so names never repeat
static void findNext() {
  uint32_t mx = 0;
  nextN = 1;
  for (Store *s : {&card, &flash}) forEachLog(*s, [&](const String &, uint32_t k, uint32_t) { if (k > mx) mx = k; });
  nextN = mx + 1;
  // and past any numbered files the listing missed (allowing for gaps of up to 50 deleted ones)
  for (uint32_t k = nextN, miss = 0; miss < 50 && k < nextN + 5000; k++) {
    if (fileExists(card, logName(k)) || fileExists(flash, logName(k))) { nextN = k + 1; miss = 0; }
    else miss++;
  }
  int count[2] = {0, 0};
  for (Store *s : {&card, &flash}) forEachLog(*s, [&](const String &, uint32_t, uint32_t) { count[s->sd]++; });
  Serial.printf("[log] found %d log(s) in the internal flash, %d on the SD card; next is %04lu\n", count[0], count[1], (unsigned long)nextN);
}

// Format the internal flash after a failed mount (Logs tab). Only then, and never by itself:
// it holds the health history as well as logs. The pod restarts afterwards.
static bool formatFlash() {
#ifndef LOGX_FAKE_FS
  if (flash.ok || open) return false;
  FFat.end();
  if (!FFat.format()) return false;
  flashBad = false;
  return true;
#else
  return false;
#endif
}

// allowFormat: only until the internal flash has mounted once (the sketch keeps that in Preferences).
// After that a mount that fails (a power cut at a bad moment) is left as it is, not wiped.
static bool begin(bool allowFormat = true) {
  flash.ok = FFat.begin(false);
  if (!flash.ok) flash.ok = FFat.begin(false);    // once more
  if (!flash.ok && allowFormat) flash.ok = FFat.begin(true);   // first use: format it
  else if (!flash.ok) { flashBad = true; err("internal storage didn't mount (left as it is)"); }
  lastCardTry = millis();
  mountCard();
  fsOk = flash.ok || card.ok;
  if (!fsOk) return false;
  static uint8_t *store = (uint8_t *)ps_malloc(BUF + 1);
  static StaticStreamBuffer_t ctl;
  if (!store) { fsOk = false; return false; }
  sb = xStreamBufferCreateStatic(BUF, 1, store, &ctl);
  findNext();
  refreshFree();
  Serial.printf("[log] logging to the %s, next log %04lu%s\n", card.ok ? card.label : flash.label, (unsigned long)nextN,
                card.ok ? "" : " (no SD card found)");
#ifndef LOGX_FAKE_FS
  ents = (Ent *)ps_malloc(sizeof(Ent) * ENT_MAX); sentTab = (Sent *)ps_malloc(sizeof(Sent) * ENT_MAX);
  jobDone = xSemaphoreCreateBinary();
  sentLoad();
  xTaskCreatePinnedToCore(task, "log", 6144, nullptr, 1, &logTask, 0);
#else
  xTaskCreatePinnedToCore(task, "log", 6144, nullptr, 1, nullptr, 0);
#endif
  return true;
}

// ---------------------------------------------------------------- UI loop side
// Close the current log; byHand = "Stop this log": don't start another until the engine has
// stopped and started again.
static void stop(bool byHand = false) {
  if (active) { active = false; closeReq = true; }
  if (byHand) held = true;
}
static void off() { stop(); held = false; }       // logging switched off in the settings

// At the log rate. engineOn decides when a drive starts / ends; boosting = in boost or on the
// throttle right now (internal-flash writes wait for it to pass).
static void sample(bool engineOn, bool boosting, const char *line) {
  if (!fsOk) return;
  uint32_t now = millis();
  busy = boosting;
  if (engineOn) lastActive = now;
  if (wasOn && !engineOn && active) syncReq = true;   // engine just stopped: save what we have
  wasOn = engineOn;
  if (!engineOn && now - lastActive > 15000) { held = false; stop(); return; }
  if (!active) {
    if (!engineOn || held || closeReq || openReq) return;
    active = true; openReq = true;
  }
  // A stream buffer takes as much as fits, so a part row would be stored and the next row glued
  // onto it: a row goes in whole or not at all. Only this task writes to it, so the space can't
  // shrink between the check and the send (the log task only frees space).
  size_t L = strlen(line);
  if (xStreamBufferSpacesAvailable(sb) < L || xStreamBufferSend(sb, line, L, 0) != L) dropped = dropped + 1;
}

// Where new logs go right now (for the web page)
static const Store &target() { return (open && cur) ? *cur : (card.ok ? card : flash); }

}  // namespace logx
