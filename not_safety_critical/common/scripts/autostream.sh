#!/usr/bin/env bash
# Start the tracker at boot so the camera video reaches QGC without anyone logging in.
#
#   autostream.sh <stage> <laptop-name>        e.g.  autostream.sh flight_outdoor osy-mac-3.local
#
# Installed on the Jetson as a user cron job (no root):
#   @reboot <repo>/generated/common/scripts/autostream.sh flight_outdoor osy-mac-3.local
#
# The laptop is found by its mDNS name, so its address may change (phone hotspot, cable): the
# name is looked up again every 10 s. If it does not resolve, the last address that worked is
# used. When the address changes the tracker is restarted with the new one, but never while a
# supervisor is running (a restart would interrupt tracking in flight). A tracker that exits is
# started again. A tracker somebody started by hand is left alone.
# Stop it:  pkill -f '[a]utostream.sh'; pkill -f '[p]d_tracker.app'
set -u
STAGE=${1:?stage folder, e.g. flight_outdoor}
NAME=${2:?laptop mDNS name or address}
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"          # generated/
LOGS="$ROOT/../logs"
mkdir -p "$LOGS"
LOG="$LOGS/autostream.log"
LAST="$LOGS/autostream.host"
exec >>"$LOG" 2>&1
exec 9>"$LOGS/autostream.lock"
flock -n 9 || { echo "$(date '+%F %T') already running"; exit 0; }

say() { echo "$(date '+%F %T') $*"; }
# The laptop's address, Wi-Fi first: the video is meant to go over the hotspot, and in flight
# there is no cable. One mDNS question is sent out of each interface (Wi-Fi ones first); the
# sender of the first answer is the laptop on that network. Falls back to the system resolver.
resolve() {
    case "$NAME" in *[!0-9.]*) ;; *) echo "$NAME"; return ;; esac        # already an address
    python3 - "$NAME" <<'PY' 2>/dev/null || getent ahostsv4 "$NAME" 2>/dev/null | awk 'NR==1{print $1}'
import socket, struct, subprocess, sys
name = sys.argv[1].rstrip('.')
q = struct.pack('>HHHHHH', 0, 0, 1, 0, 0, 0)
q += b''.join(bytes([len(x)]) + x.encode() for x in name.split('.')) + b'\0'
q += struct.pack('>HH', 1, 0x8001)                       # A record, unicast answer wanted
ifs = []
for line in subprocess.run(['ip', '-4', '-br', 'addr'], capture_output=True, text=True).stdout.splitlines():
    f = line.split()
    if len(f) >= 3 and f[0] != 'lo' and f[1] == 'UP':
        ifs += [(not f[0].startswith('wl'), f[0], a.split('/')[0]) for a in f[2:]]
for _, dev, addr in sorted(ifs):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind((addr, 0))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(addr))
        s.settimeout(1.0)
        s.sendto(q, ('224.0.0.251', 5353))
        data, src = s.recvfrom(1500)
        if len(data) >= 12 and struct.unpack('>H', data[6:8])[0] > 0:
            print(src[0]); sys.exit(0)
    except OSError:
        pass
    finally:
        s.close()
sys.exit(1)
PY
}
on_wifi() { ip route get "$1" 2>/dev/null | grep -q ' dev wl'; }
supervised() { curl -s -m 2 http://127.0.0.1:8080/health 2>/dev/null | grep -q '"supervisor": {'; }

say "start: stage $STAGE, video to $NAME"
pid=""; host=""
trap '[ -n "$pid" ] && kill "$pid" 2>/dev/null; exit 0' TERM INT
while true; do
    ip=$(resolve)
    [ -z "$ip" ] && [ -z "$host" ] && [ -f "$LAST" ] && ip=$(cat "$LAST")
    if [ -n "$pid" ] && ! kill -0 "$pid" 2>/dev/null; then
        say "tracker exited"; pid=""
    fi
    # One lost mDNS answer must not move the stream: a new address is taken only when it is on
    # Wi-Fi (always preferred) or when the laptop no longer answers at the address in use.
    if [ -n "$ip" ] && [ "$ip" != "$host" ] && [ -n "$host" ] && ! on_wifi "$ip" \
            && ping -c 1 -W 1 "$host" >/dev/null 2>&1; then
        ip=$host
    fi
    if [ -n "$ip" ] && [ "$ip" != "$host" ] && [ -n "$pid" ] && ! supervised; then
        say "laptop moved $host -> $ip: restarting the tracker"
        kill "$pid" 2>/dev/null; wait "$pid" 2>/dev/null; pid=""
    fi
    if [ -z "$pid" ] && [ -n "$ip" ]; then
        if pgrep -f '[p]d_tracker.app' >/dev/null; then
            :                                   # started by hand: leave it alone
        else
            host=$ip; echo "$ip" >"$LAST"
            say "tracker -> $ip"
            bash "$ROOT/$STAGE/scripts/tracker.sh" --stream-host "$ip" 9>&- &
            pid=$!
        fi
    fi
    sleep 10
done
