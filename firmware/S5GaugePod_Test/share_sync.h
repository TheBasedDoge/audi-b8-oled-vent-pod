// =====================================================================
//  S5 Gauge Pod - the shared folder at home (SMB): logs go out, firmware comes in
//
//  Any SMB 2/3 share works: Windows, Samba, a NAS. In the folder given in the settings the pod uses
//    logs/       log_0001.csv ... (made if it isn't there)
//    firmware/   S5GaugePod_v1.4.0.bin ... (firmware/release/ is looked in too)
//
//  A log is sent from where the copy on the share ends, so a drive cut short by the key (or the edge of
//  the Wi-Fi) carries on next time, and the log being recorded can be topped up every few seconds.
//  Before adding to a file its last bytes are compared with ours: log numbers start again if the pod's
//  storage is ever formatted, and then the new drive gets its own name (log_0007_2.csv).
//  Nothing on the share is ever deleted or shortened.
//
//  Plain C++ on libsmb2 (src/smb2), so tools/share_test.cpp runs it against a real Samba server.
// =====================================================================
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <errno.h>
extern "C" {
#include "src/smb2/smb2.h"
#include "src/smb2/libsmb2.h"
}

namespace share {

struct Cfg { char host[64], name[64], dir[96], domain[32], user[48], pass[64]; };

// "\\server\share\folder", "//server/share/folder" or "smb://server/share". False if there's no share in it.
static bool parsePath(const char *in, Cfg &c) {
  char t[200]; size_t n = 0;
  while (*in == ' ') in++;
  if (!strncmp(in, "smb:", 4)) in += 4;
  for (; *in && n < sizeof(t) - 1; in++) t[n++] = *in == '\\' ? '/' : *in;
  while (n && (t[n - 1] == '/' || t[n - 1] == ' ')) n--;
  t[n] = 0;
  const char *p = t; while (*p == '/') p++;
  const char *s = strchr(p, '/');
  if (!s || s == p) return false;
  const char *q = s; while (*q == '/') q++;
  if (!*q) return false;
  const char *e = strchr(q, '/');
  size_t hl = s - p, nl = e ? (size_t)(e - q) : strlen(q);
  if (hl >= sizeof(c.host) || nl >= sizeof(c.name)) return false;
  memcpy(c.host, p, hl); c.host[hl] = 0;
  memcpy(c.name, q, nl); c.name[nl] = 0;
  while (e && *e == '/') e++;
  if (e && strlen(e) >= sizeof(c.dir)) return false;
  snprintf(c.dir, sizeof(c.dir), "%.*s", (int)sizeof(c.dir) - 1, e ? e : "");
  return true;
}
// "DOMAIN\user" or just "user"
static void parseUser(const char *in, Cfg &c) {
  const char *b = strpbrk(in, "\\/");
  c.domain[0] = 0;
  if (b && (size_t)(b - in) < sizeof(c.domain)) { memcpy(c.domain, in, b - in); c.domain[b - in] = 0; in = b + 1; }
  snprintf(c.user, sizeof(c.user), "%.*s", (int)sizeof(c.user) - 1, in);
}

// "S5GaugePod_v1.4.0.bin" (or v1.4) -> 10400, anything else 0
static uint32_t versionOf(const char *s) {
  unsigned a = 0, b = 0, d = 0; int used = 0;
  if (sscanf(s, "%u.%u%n", &a, &b, &used) < 2 || !used) return 0;
  s += used;
  if (*s == '.' && s[1] >= '0' && s[1] <= '9') { if (sscanf(s + 1, "%u%n", &d, &used) != 1) return 0; s += 1 + used; }
  if (*s && strcmp(s, ".bin")) return 0;             // 1.4.0-beta, "1.4.0 (1).bin": not a release
  return a > 200 || b > 99 || d > 99 ? 0 : a * 10000 + b * 100 + d;
}
static uint32_t versionOfFile(const char *f) { return strncmp(f, "S5GaugePod_v", 12) ? 0 : versionOf(f + 12); }

struct Client {
  smb2_context *c = nullptr;
  char err[110] = "";
  bool lost = false;                                  // the connection itself is gone: start again

  void why(const Cfg *cfg, const char *doing) {
    uint32_t nt = c ? (uint32_t)smb2_get_nterror(c) : 0;
    const char *e = c ? smb2_get_error(c) : "";
    if (strstr(e, "LOGON_FAILURE") || nt == 0xC000006D) snprintf(err, sizeof(err), "The share refused that user name or password");
    else if (strstr(e, "BAD_NETWORK_NAME") || nt == 0xC00000CC) snprintf(err, sizeof(err), "There's no share called \"%.36s\" on %.36s", cfg ? cfg->name : "that", cfg ? cfg->host : "it");
    else if (strstr(e, "ACCESS_DENIED") || nt == 0xC0000022) snprintf(err, sizeof(err), "That user isn't allowed to %s", doing);
    else if (strstr(e, "DISK_FULL") || nt == 0xC000007F) snprintf(err, sizeof(err), "The share is full");
    else if (cfg) snprintf(err, sizeof(err), "Can't reach the share on %s", cfg->host);
    else snprintf(err, sizeof(err), "Couldn't %s (%.60s)", doing, e);
  }
  bool connect(const Cfg &cfg) {
    close();
    err[0] = 0; lost = false;
    c = smb2_init_context();
    if (!c) { snprintf(err, sizeof(err), "Not enough memory"); return false; }
    smb2_set_timeout(c, 8);
    smb2_set_security_mode(c, SMB2_NEGOTIATE_SIGNING_ENABLED);
    if (cfg.domain[0]) smb2_set_domain(c, cfg.domain);
    smb2_set_password(c, cfg.pass);
    if (smb2_connect_share(c, cfg.host, cfg.name, cfg.user) < 0) { why(&cfg, "open the share"); close(); return false; }
    return true;
  }
  void close() { if (!c) return; if (!lost) smb2_disconnect_share(c); smb2_destroy_context(c); c = nullptr; }
  // >= 0 the size, -1 not there, -2 couldn't ask
  int64_t size(const char *path) {
    struct smb2_stat_64 st;
    int r = smb2_stat(c, path, &st);
    if (r == 0) return (int64_t)st.smb2_size;
    if (r == -ENOENT) return -1;
    why(nullptr, "look at the share"); lost = true;
    return -2;
  }
  // make each folder of "a/b/c" that isn't there
  bool makeDirs(const char *path) {
    if (!*path) return true;
    struct smb2_stat_64 st;
    if (smb2_stat(c, path, &st) == 0) return st.smb2_type == SMB2_TYPE_DIRECTORY;
    char t[200];
    for (const char *s = path; ; s++) {
      if (*s && *s != '/') continue;
      size_t n = s - path; if (n >= sizeof(t)) return false;
      memcpy(t, path, n); t[n] = 0;
      if (n && smb2_stat(c, t, &st) != 0 && smb2_mkdir(c, t) != 0 && smb2_stat(c, t, &st) != 0) { why(nullptr, "make its folder there"); return false; }
      if (!*s) return true;
    }
  }
};

// Reads n bytes of the local file at off into b; returns how many it got (fewer = stop)
typedef int (*ReadFn)(void *ctx, uint32_t off, uint8_t *b, int n);
typedef bool (*StopFn)();
enum Res { SAME, SENT, STOPPED, FAILED };

static const int TAIL = 512;
// Is the start of our file what's already there? (its last bytes against ours at the same place)
static int matches(Client &k, smb2fh *f, uint64_t there, ReadFn rd, void *ctx, uint8_t *buf) {
  int n = there < (uint64_t)TAIL ? (int)there : TAIL;
  if (!n) return 1;
  if (smb2_pread(k.c, f, buf, n, there - n) != n) { k.why(nullptr, "read back from the share"); k.lost = true; return -1; }
  if (rd(ctx, (uint32_t)(there - n), buf + TAIL, n) != n) { snprintf(k.err, sizeof(k.err), "Couldn't read the log"); return -1; }
  return !memcmp(buf, buf + TAIL, n);
}

// Send localSize bytes of a log to dir/name, from where the copy there ends. sent counts bytes moved.
static Res pushFile(Client &k, const char *dir, const char *name, uint32_t localSize, ReadFn rd, void *ctx,
                    uint8_t *buf, int bufN, StopFn stop, volatile uint32_t *sent) {
  char path[220]; char stem[40]; snprintf(stem, sizeof(stem), "%s", name);
  char *dot = strrchr(stem, '.'); if (dot) *dot = 0;
  for (int alt = 1; alt < 10; alt++) {
    if (alt == 1) snprintf(path, sizeof(path), "%s%s%s", dir, *dir ? "/" : "", name);
    else snprintf(path, sizeof(path), "%s%s%s_%d.csv", dir, *dir ? "/" : "", stem, alt);
    int64_t there = k.size(path);
    if (there == -2) return FAILED;
    if (there > (int64_t)localSize) continue;          // longer than ours: another drive with this number
    smb2fh *f = smb2_open(k.c, path, there == (int64_t)localSize ? O_RDONLY : there < 0 ? (O_RDWR | O_CREAT) : O_RDWR);
    if (!f) { k.why(nullptr, "write there"); return FAILED; }
    if (there < 0) there = 0;
    int m = matches(k, f, (uint64_t)there, rd, ctx, buf);
    if (m <= 0) { if (!k.lost) smb2_close(k.c, f); if (m < 0) return FAILED; continue; }
    Res r = there == (int64_t)localSize ? SAME : SENT;
    uint32_t off = (uint32_t)there;
    while (off < localSize) {
      if (stop && stop()) { r = STOPPED; break; }
      int n = localSize - off < (uint32_t)bufN ? (int)(localSize - off) : bufN;
      n = rd(ctx, off, buf, n);
      if (n <= 0) { snprintf(k.err, sizeof(k.err), "Couldn't read the log"); r = FAILED; break; }
      int done = 0;
      while (done < n) {
        int w = smb2_pwrite(k.c, f, buf + done, n - done, off + done);
        if (w <= 0) { k.why(nullptr, "write there"); k.lost = true; break; }
        done += w;
      }
      off += done; if (sent) *sent = *sent + done;
      if (done < n) { r = FAILED; break; }
    }
    if (!k.lost && smb2_close(k.c, f) < 0) { k.why(nullptr, "finish the file"); k.lost = true; r = FAILED; }
    return r;
  }
  snprintf(k.err, sizeof(k.err), "Too many different drives called %s there", name);
  return FAILED;
}

// The newest release in dir/firmware or dir/firmware/release that's newer than have and isn't skip.
struct Fw { char path[220], ver[16]; uint32_t v, size; };
static bool newestFw(Client &k, const char *dir, uint32_t have, uint32_t skip, Fw &out) {
  out.v = 0;
  for (const char *sub : {"firmware", "firmware/release"}) {
    char p[160]; snprintf(p, sizeof(p), "%s%s%s", dir, *dir ? "/" : "", sub);
    struct smb2dir *d = smb2_opendir(k.c, p);
    if (!d) continue;                                  // no such folder: nothing to offer
    while (struct smb2dirent *e = smb2_readdir(k.c, d)) {
      uint32_t v = versionOfFile(e->name);
      // an app image is 1 to 3 MB: smaller is a copy still being made
      if (v <= have || v == skip || v <= out.v || e->st.smb2_size < 1000000 || e->st.smb2_size > 3145728 || strlen(e->name) > 40) continue;
      out.v = v; out.size = (uint32_t)e->st.smb2_size;
      snprintf(out.path, sizeof(out.path), "%s/%s", p, e->name);
      snprintf(out.ver, sizeof(out.ver), "%u.%u.%u", (unsigned)(v / 10000), (unsigned)(v / 100 % 100), (unsigned)(v % 100));
    }
    smb2_closedir(k.c, d);
  }
  return out.v != 0;
}
// Read it whole, a piece at a time, into sink (false = stop). True when every byte arrived.
typedef bool (*SinkFn)(void *ctx, const uint8_t *b, int n, uint32_t off, uint32_t total);
static bool pullFile(Client &k, const char *path, uint32_t size, uint8_t *buf, int bufN, SinkFn sink, void *ctx, StopFn stop) {
  smb2fh *f = smb2_open(k.c, path, O_RDONLY);
  if (!f) { k.why(nullptr, "open the update"); return false; }
  uint32_t off = 0; bool ok = true;
  while (off < size && ok) {
    if (stop && stop()) { snprintf(k.err, sizeof(k.err), "Stopped: the car is moving"); ok = false; break; }
    int n = smb2_pread(k.c, f, buf, size - off < (uint32_t)bufN ? (int)(size - off) : bufN, off);
    if (n <= 0) { k.why(nullptr, "read the update"); k.lost = n < 0; ok = false; break; }
    if (!sink(ctx, buf, n, off, size)) { ok = false; break; }
    off += n;
  }
  if (!k.lost) smb2_close(k.c, f);
  return ok && off == size;
}

}  // namespace share
