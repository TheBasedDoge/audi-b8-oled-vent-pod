// Desktop stand-in for what obd_ble.h uses: NimBLE, FreeRTOS semaphores, millis(), Serial. The "adapter"
// is a function (fakeAdapter) that gets each command and returns the reply; time is fakeMs.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdarg.h>
#include <ctype.h>
#include <string>
#include <vector>
#include <functional>
extern uint32_t fakeMs;
extern std::function<std::string(const std::string &)> fakeAdapter;     // "" = no prompt (a timeout)
static inline uint32_t millis() { return fakeMs; }
#ifndef __APPLE__
static inline size_t fakeStrlcpy(char *d, const char *s, size_t n) { size_t L = strlen(s); if (n) { size_t k = L < n - 1 ? L : n - 1; memcpy(d, s, k); d[k] = 0; } return L; }
#define strlcpy fakeStrlcpy
#endif
struct FakeSerial { template <class... A> void printf(const char *, A...) {} void println(const char *) {} };
static FakeSerial Serial;
#define F(x) x
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) (void)(x)
#define portEXIT_CRITICAL(x) (void)(x)
#define pdMS_TO_TICKS(x) (x)
#define pdTRUE 1
struct FakeSem { bool given = false; };
typedef FakeSem *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateBinary() { return new FakeSem; }
static inline void xSemaphoreGive(SemaphoreHandle_t s) { s->given = true; }
static inline int xSemaphoreTake(SemaphoreHandle_t s, uint32_t ms) { if (s->given) { s->given = false; return 1; } fakeMs += ms; return 0; }
extern std::function<void()> fakeTick;                                  // called on every vTaskDelay (a test can stop a loop from it)
static inline void vTaskDelay(uint32_t ms) { fakeMs += ms; if (fakeTick) fakeTick(); }
static inline int xTaskCreatePinnedToCore(void (*)(void *), const char *, int, void *, int, void *, int) { return 1; }
#define BLE_ADDR_PUBLIC 0
struct NimBLEUUID { NimBLEUUID(uint16_t) {} std::string toString() const { return ""; } };
struct NimBLEAddress { std::string toString() const { return "aa:bb"; } int getType() const { return 0; } };
struct NimBLEAdvertisedDevice { std::string getName() const { return "VEEPEAK"; } NimBLEAddress getAddress() const { return {}; } int getRSSI() const { return -50; } bool isAdvertisingService(NimBLEUUID) const { return true; } };
struct NimBLEScanResults { int n = 1; NimBLEAdvertisedDevice d; int getCount() { return n; } const NimBLEAdvertisedDevice *getDevice(int) { return &d; } };
struct NimBLEScan { void setActiveScan(bool) {} void setInterval(int) {} void setWindow(int) {} NimBLEScanResults getResults(uint32_t ms, bool) { fakeMs += ms; return {}; } void clearResults() {} };
struct NimBLERemoteCharacteristic;
typedef void (*FakeNotify)(NimBLERemoteCharacteristic *, uint8_t *, size_t, bool);
extern FakeNotify fakeNotify;
struct NimBLERemoteCharacteristic {
  bool canNotify() { return true; } bool canWrite() { return true; } bool canWriteNoResponse() { return true; }
  bool subscribe(bool, FakeNotify f) { fakeNotify = f; return true; }
  bool writeValue(const uint8_t *d, size_t n, bool) {
    std::string c((const char *)d, n); while (!c.empty() && c.back() == '\r') c.pop_back();
    std::string r = fakeAdapter(c); if (r.empty()) return true;
    fakeNotify(nullptr, (uint8_t *)r.data(), r.size(), true); return true;
  }
};
struct NimBLERemoteService { NimBLERemoteCharacteristic c; NimBLERemoteCharacteristic *getCharacteristic(const char *) { return &c; } std::vector<NimBLERemoteCharacteristic *> getCharacteristics(bool) { return {&c}; } NimBLEUUID getUUID() { return NimBLEUUID(0); } };
struct NimBLEClient; struct NimBLEClientCallbacks { virtual void onDisconnect(NimBLEClient *, int) {} virtual ~NimBLEClientCallbacks() {} };
struct NimBLEClient {
  bool up = false; NimBLEClientCallbacks *cb = nullptr; NimBLERemoteService s;
  bool isConnected() { return up; } bool connect(NimBLEAddress) { fakeMs += 300; up = true; return true; }
  void disconnect() { if (!up) return; up = false; if (cb) cb->onDisconnect(this, 0); }
  void setClientCallbacks(NimBLEClientCallbacks *c, bool) { cb = c; } void setConnectTimeout(int) {} void setConnectionParams(int, int, int, int) {}
  bool updateConnParams(int, int, int, int) { return true; } void secureConnection() {}
  NimBLERemoteService *getService(const char *) { return &s; } std::vector<NimBLERemoteService *> getServices(bool) { return {&s}; }
};
struct NimBLEDevice { static void init(const char *) {} static void setSecurityAuth(bool, bool, bool) {} static NimBLEScan *getScan() { static NimBLEScan s; return &s; } static NimBLEClient *createClient() { return new NimBLEClient; } };
