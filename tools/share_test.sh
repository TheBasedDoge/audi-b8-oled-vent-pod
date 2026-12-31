#!/bin/sh
# (stops any other smbd on this machine)
# Builds tools/share_test.cpp and tools/home_test.cpp with the pod's own copy of libsmb2 and runs them against a throwaway Samba server.
# usage: sh tools/share_test.sh ["extra smb.conf line" ...]
set -e
cd "$(dirname "$0")/.."
R=0; T=$(mktemp -d); mkdir -p "$T/share/Audi S5" "$T/o" "$T/s"; chmod -R 777 "$T/share"; chmod 755 "$T"
for f in firmware/S5GaugePod_Test/src/smb2/*.c; do echo "$f"; done | xargs -P 4 -I{} sh -c 'gcc -g -O1 -fsanitize=address -w -D_GNU_SOURCE -DHAVE_STDINT_H -DHAVE_STDLIB_H -DHAVE_STRING_H -DHAVE_UNISTD_H -DHAVE_SYS_TYPES_H -DHAVE_SYS_SOCKET_H -DHAVE_SYS_IOCTL_H -DHAVE_SYS_UIO_H -DHAVE_SYS_TIME_H -DHAVE_TIME_H -DHAVE_POLL_H -DHAVE_NETDB_H -DHAVE_NETINET_IN_H -DHAVE_NETINET_TCP_H -DHAVE_ARPA_INET_H -DHAVE_ERRNO_H -DHAVE_FCNTL_H -DHAVE_SOCKADDR_STORAGE -DHAVE_SYS_FCNTL_H -DHAVE_LINGER -DHAVE_GETRANDOM -DHAVE_SYS_RANDOM_H -DHAVE_GETENTROPY -DSTDC_HEADERS -c "{}" -o "'"$T"'/o/$(basename "{}" .c).o"'
g++ -std=c++17 -g -O1 -fsanitize=address -w -Ifirmware/S5GaugePod_Test tools/share_test.cpp "$T"/o/*.o -o "$T/share_test"
g++ -std=c++17 -g -O1 -fsanitize=address -w -Ifirmware/S5GaugePod_Test -Itools/fakes_home tools/home_test.cpp "$T"/o/*.o -o "$T/home_test" -pthread
id gauge >/dev/null 2>&1 || useradd -M gauge
cat > "$T/pod-smb.conf" <<C
[global]
  smb ports = 4455
  interfaces = lo
  bind interfaces only = yes
  private dir = $T/s
  lock directory = $T/s
  state directory = $T/s
  cache directory = $T/s
  pid directory = $T/s
  ncalrpc dir = $T/s/rpc
  log file = $T/s/log
  passdb backend = tdbsam:$T/s/passdb.tdb
  disable spoolss = yes
  load printers = no
  server role = standalone
$(for l in "$@"; do echo "  $l"; done)
[pod]
  path = $T/share
  read only = no
  valid users = gauge
C
printf 'pw-123 x\npw-123 x\n' | smbpasswd -c "$T/pod-smb.conf" -s -a gauge >/dev/null
pkill -9 smbd || true; sleep 0.5       # one left over from an earlier run would answer instead
smbd -D -s "$T/pod-smb.conf" >/dev/null 2>&1; sleep 1
timeout 100 "$T/share_test" 127.0.0.1:4455 "$T/share" || R=$?
if [ $# = 0 ] && [ $R = 0 ]; then
  smbd -D -s "$T/pod-smb.conf" >/dev/null 2>&1; sleep 1
  timeout 400 "$T/home_test" 127.0.0.1:4455 "$T/share" || R=$?
fi
pkill -9 smbd || true; rm -rf "$T"; exit $R
