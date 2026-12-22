// =====================================================================
//  S5 Gauge Pod - VW TP2.0 (the older VW diagnostic transport), what a tester needs to read
//  measuring blocks: putting received CAN frames back together and decoding a block.
//
//  Used by the damper test (obd_ble.h). The adaptive damper module (J250) answers on this, not on
//  UDS. The protocol was worked out on the car with a CANable (2026-12); the adapter runs with its
//  own message formatting off, so each reply line here is one raw CAN frame in hex.
//
//  First byte of a frame: Bx = acknowledged, x expected next; 9x = the same, not ready yet; A1 =
//  channel parameters, A3 = "still there?", A8 = channel closed; 0x-3x = data with sequence number x:
//  0 = more to come, acknowledge now; 1 = last one, acknowledge; 2 = more to come; 3 = last one, no
//  acknowledge. The joined data starts with its length (2 bytes).
//
//  Plain C++ (no Arduino calls), tested by tools/damper_test.cpp.
// =====================================================================
#pragma once
#include <stdint.h>
#include <string.h>

namespace tp20 {

static inline int hx(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1; }

// The next line of a reply that is a CAN frame (1-8 bytes of hex). Text (NO DATA, STOPPED, ?) is skipped.
static bool nextFrame(const char *&p, uint8_t *b, int &n) {
  while (*p) {
    const char *s = p;
    while (*p && *p != '\r' && *p != '\n') p++;
    const char *e = p;
    while (*p == '\r' || *p == '\n') p++;
    int L = (int)(e - s);
    if (L < 2 || L > 16 || L % 2) continue;
    bool ok = true;
    for (int i = 0; i < L; i++) if (hx(s[i]) < 0) ok = false;
    if (!ok) continue;
    n = L / 2;
    for (int i = 0; i < n; i++) b[i] = (uint8_t)(hx(s[2 * i]) * 16 + hx(s[2 * i + 1]));
    return true;
  }
  return false;
}

// The answer to opening a channel ("00 D0 00 03 xx xx 01"): the module sends to us on `rx` (what we
// asked for) and listens on the other of the two IDs. 0 = refused (code = D6..D8) or no answer (code = 0).
static uint16_t parseOpen(const char *reply, uint16_t rx, uint8_t &code) {
  uint8_t b[8]; int n; code = 0;
  while (nextFrame(reply, b, n)) {
    if (n < 2 || (b[1] & 0xF0) != 0xD0) continue;
    code = b[1];
    if (code != 0xD0 || n < 6) return 0;
    uint16_t a = (uint16_t)((b[3] & 0x0F) << 8 | b[2]), c = (uint16_t)((b[5] & 0x0F) << 8 | b[4]);
    return a == rx ? c : a;
  }
  return 0;
}
static bool hasParams(const char *reply) { uint8_t b[8]; int n; while (nextFrame(reply, b, n)) if (b[0] == 0xA1) return true; return false; }

// One message being received. seq = the sequence number expected next (kept by the caller between messages)
struct Rx {
  uint8_t buf[72]; int n = 0;
  uint8_t seq = 0;
  bool done = false, needAck = false, gap = false, resend = false, test = false, closed = false;
  int acks = 0, frames = 0;                           // B / 9 frames seen; data frames taken
  void feed(const char *reply) {
    uint8_t b[8]; int k;
    while (nextFrame(reply, b, k)) {
      if (b[0] == 0xA3) { test = true; continue; }
      if (b[0] == 0xA8) { closed = true; continue; }
      int op = b[0] >> 4, s = b[0] & 15;
      if (op == 0xB || op == 0x9) { acks++; continue; }
      if (op > 3) continue;
      if (s != seq) {                                  // one we've had: our acknowledge didn't get there in time
        if (((seq - s) & 15) <= 4) { resend = true; if (op <= 1) needAck = true; } else gap = true;
        continue;
      }
      seq = (uint8_t)((seq + 1) & 15); frames++;
      for (int i = 1; i < k && n < (int)sizeof(buf); i++) buf[n++] = b[i];
      if (op <= 1) needAck = true;
      if (op & 1) done = true;
    }
  }
  int len() const { return n >= 2 ? (buf[0] << 8 | buf[1]) : 0; }
  bool whole() const { return done && !gap && len() > 0 && n - 2 >= len(); }
  const uint8_t *data() const { return buf + 2; }
};

// A measuring block ("61 <block>", then <type> <a> <b> each): up to 4 values; have[] = that slot decoded.
// Returns how many decoded (-1 = not this block's answer).
static int parseBlock(const uint8_t *d, int n, uint8_t block, float *v, bool *have) {
  for (int i = 0; i < 4; i++) { v[i] = 0; have[i] = false; }
  if (n < 2 || d[0] != 0x61 || d[1] != block) return -1;
  int got = 0;
  for (int i = 0; i < 4 && 2 + i * 3 + 2 < n; i++) {
    float a = d[2 + i * 3 + 1], b = d[2 + i * 3 + 2];
    switch (d[2 + i * 3]) {
      case 0x18: v[i] = a * b * 0.001f; break;          // A
      case 0x17: v[i] = a * b / 256.0f; break;          // %
      case 0x08: v[i] = a * b * 0.1f; break;            // number
      case 0x05: v[i] = a * (b - 100) * 0.1f; break;    // degC
      default: continue;                                // 25 = an empty slot
    }
    have[i] = true; got++;
  }
  return got;
}

}  // namespace tp20
