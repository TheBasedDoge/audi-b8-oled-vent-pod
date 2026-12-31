// Desktop stand-ins for what home_link.h uses (tools/home_test.cpp): FreeRTOS tasks are threads, the
// radio and the flash are scripted by the test, the network is real.
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <algorithm>
using std::max; using std::min;
static uint32_t millis() { static auto t0 = std::chrono::steady_clock::now(); return 1000 + (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count(); }
struct FakeSerial { bool quiet = true; void printf(const char *f, ...) { if (quiet) return; ::printf("        "); va_list a; va_start(a, f); vprintf(f, a); va_end(a); } };
static FakeSerial Serial;
static void *ps_malloc(size_t n) { return malloc(n); }
typedef std::recursive_mutex portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(m) (m)->lock()
#define portEXIT_CRITICAL(m) (m)->unlock()
struct FakeTask { std::mutex m; std::condition_variable c; int n = 0; };
typedef FakeTask *TaskHandle_t; typedef uint8_t StackType_t; typedef int StaticTask_t;
static thread_local FakeTask *thisTask = nullptr;
#define pdTRUE 1
#define portMAX_DELAY 0
#define pdMS_TO_TICKS(x) (x)
static void vTaskDelay(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static void ulTaskNotifyTake(int, int) { std::unique_lock<std::mutex> l(thisTask->m); thisTask->c.wait(l, [] { return thisTask->n > 0; }); thisTask->n = 0; }
static void xTaskNotifyGive(TaskHandle_t t) { std::lock_guard<std::mutex> l(t->m); t->n++; t->c.notify_all(); }
static TaskHandle_t xTaskCreateStaticPinnedToCore(void (*f)(void *), const char *, int, void *a, int, StackType_t *, StaticTask_t *, int) { auto *t = new FakeTask; std::thread([=] { thisTask = t; f(a); }).detach(); return t; }
class String : public std::string { public: using std::string::string; };
struct IPAddress { uint8_t b[4]; IPAddress(int a, int c, int d, int e) : b{(uint8_t)a, (uint8_t)c, (uint8_t)d, (uint8_t)e} {} uint8_t operator[](int i) const { return b[i]; } bool operator!=(const IPAddress &o) const { return memcmp(b, o.b, 4); } String toString() const { char t[20]; snprintf(t, sizeof(t), "%d.%d.%d.%d", b[0], b[1], b[2], b[3]); return t; } };
enum { WIFI_MODE_STA = 1, WIFI_AP_STA = 3, WL_CONNECTED = 3, WL_DISCONNECTED = 6, WIFI_SCAN_RUNNING = -1, WIFI_SCAN_FAILED = -2 };
struct FakeWiFi {
  // scripted: in range, its name, its password, its channel, its subnet
  bool there = false; const char *name = "Home net"; const char *pw = "house 1234"; int ch = 6; int sub = 1; int rssiV = -60;
  int mode_ = 2, scans = 0, fullScans = 0, joins = 0; bool sleep = false, badOrder = false, joined = false; int found = -2; bool auto_ = true;
  int getMode() { return mode_; }
  void setSleep(bool on) { sleep = on; }
  bool mode(int m) { if ((m & 1) && !sleep) badOrder = true; mode_ = m; return true; }
  void setAutoReconnect(bool a) { auto_ = a; }
  void scanDelete() { found = -2; }
  int scanNetworks(bool, bool, bool, int, int c, const char *s) { scans++; if (!c) fullScans++; found = there && !strcmp(s, name) && (!c || c == ch) ? 1 : 0; return -1; }
  int scanComplete() { return found; }
  String SSID(int) { return name; } int RSSI(int) { return rssiV; } int RSSI() { return rssiV; } int channel(int) { return ch; } uint8_t *BSSID(int) { static uint8_t b[6]; return b; }
  void begin(const char *s, const char *p, int c, const uint8_t *) { joins++; joined = there && !strcmp(s, name) && !strcmp(p ? p : "", pw) && c == ch; }
  int status() { return joined && there ? WL_CONNECTED : WL_DISCONNECTED; }
  IPAddress localIP() { return joined ? IPAddress(192, 168, sub, 77) : IPAddress(0, 0, 0, 0); }
  void disconnect(bool) { joined = false; }
};
static FakeWiFi WiFi;
struct FakeUpdate {
  std::string got; size_t want = 0; bool run = false, fail = false; int begins = 0, aborts = 0, ends = 0; bool corrupt = false;
  bool begin(size_t n, int) { if (run) return false; begins++; run = true; want = n; got.clear(); return true; }
  size_t write(uint8_t *b, size_t n) { if (!run || fail) return 0; got.append((char *)b, n); return n; }
  bool end(bool) { bool ok = run && got.size() == want && !corrupt; run = false; if (ok) ends++; return ok; }
  void abort() { run = false; aborts++; }
  bool isRunning() { return run; }
  const char *errorString() { return "flash write failed"; }
};
static FakeUpdate Update;
#define U_FLASH 0
static int bootSetBack = 0;
static int esp_ota_set_boot_partition(const void *) { bootSetBack++; return 0; }
static const void *esp_ota_get_running_partition() { return ""; }
struct FakePrefs { std::map<std::string, uint32_t> v; uint32_t getUInt(const char *k, uint32_t d) { return v.count(k) ? v[k] : d; } uint8_t getUChar(const char *k, uint8_t d) { return (uint8_t)getUInt(k, d); } void putUInt(const char *k, uint32_t x) { v[k] = x; } void putUChar(const char *k, uint8_t x) { v[k] = x; } void remove(const char *k) { v.erase(k); } };
static FakePrefs prefs;
