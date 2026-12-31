#!/usr/bin/env python3
"""Copy the parts of libsmb2 (LGPL 2.1, https://github.com/sahlberg/libsmb2) the pod uses into the sketch.

usage: python3 tools/vendor_smb2.py /path/to/libsmb2
The Arduino IDE has no way to give a library its own include paths or defines, so everything goes flat into
firmware/S5GaugePod_Test/src/smb2, includes point there, and pod_smb2.h carries the defines. The code itself
isn't changed. Run it again to move to a newer libsmb2."""
import os, re, shutil, subprocess, sys
src = sys.argv[1]
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "firmware", "S5GaugePod_Test", "src", "smb2")
srcs = re.findall(r"^\s+([\w-]+\.c)$", open(f"{src}/lib/sources.cmake").read(), re.M)
heads = [f"{src}/lib/{f}" for f in os.listdir(f"{src}/lib") if f.endswith(".h") and "apple" not in f]
heads += [f"{src}/include/smb2/{f}" for f in os.listdir(f"{src}/include/smb2")]
heads += [f"{src}/include/{f}" for f in ("libsmb2-private.h", "portable-endian.h", "slist.h", "asprintf.h")]
heads += [f"{src}/include/esp/config.h"]
names = {os.path.basename(h) for h in heads}
shutil.rmtree(out, ignore_errors=True); os.makedirs(out)
def fix(t):
    def inc(m):
        b = os.path.basename(m.group(2))
        return f'{m.group(1)}"{b}"' if b in names else m.group(0)
    return re.sub(r'(#\s*include\s+)[<"]([\w./-]+)[>"]', inc, t)
for h in heads:
    open(f"{out}/{os.path.basename(h)}", "w").write(fix(open(h).read()))
for c in srcs:
    open(f"{out}/{c}", "w").write('#include "pod_smb2.h"   /* added by tools/vendor_smb2.py */\n' + fix(open(f"{src}/lib/{c}").read()))
open(f"{out}/pod_smb2.h", "w").write("""/* Defines libsmb2's own build passes on the command line (tools/vendor_smb2.py). */
#ifndef POD_SMB2_H
#define POD_SMB2_H
#ifdef ESP_PLATFORM
#define HAVE_CONFIG_H 1
#define NEED_READV 1
#define NEED_WRITEV 1
#define NEED_GETLOGIN_R 1
#endif
#ifndef _U_
#define _U_ __attribute__((unused))
#endif
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#endif
""")
shutil.copy(f"{src}/LICENCE-LGPL-2.1.txt", out)
rev = subprocess.run(["git", "-C", src, "log", "-1", "--format=%H %ad", "--date=short"], capture_output=True, text=True).stdout.strip()
open(f"{out}/README.md", "w").write(f"libsmb2, unchanged apart from include lines, copied by tools/vendor_smb2.py from\nhttps://github.com/sahlberg/libsmb2 at {rev}\nLicense: LGPL 2.1 (LICENCE-LGPL-2.1.txt).\n")
print(len(srcs), "sources,", len(heads), "headers")
