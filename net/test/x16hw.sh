#!/bin/bash
# Drive the X16 core on a MiSTer from a PC (key-based ssh), for hardware tests:
#   x16hw.sh type "text"     type on the X16 (~ = RETURN, ` = Esc, {dollar} = $)
#   x16hw.sh osd KEY ...     OSD keys (F12 DOWN UP ENTER ...)
#   x16hw.sh shot FILE.png   screenshot, copied to FILE.png
#   x16hw.sh cmd "command"   shell command on the MiSTer
# Uses the uinput scripts from C65_MiSTer/scripts (MISTER_SCRIPTS overrides).
SC=${MISTER_SCRIPTS:-$(cd "$(dirname "$0")/../../../C65_MiSTer/scripts" && pwd)}
H=${MISTER:-root@MiSTer.local}; O="-o BatchMode=yes -o ConnectTimeout=10 -o HostKeyAlias=mister.local"
case "$1" in
type) T=$(mktemp); printf '%s' "$2" > "$T"; scp -q $O "$T" $H:/tmp/t.txt; rm -f "$T"
      ssh $O $H 'python3 - "$(cat /tmp/t.txt)"' < "$SC/mister_type.py" ;;
osd)  shift; ssh $O $H python3 - "$@" < "$SC/mister_osd.py" ;;
shot) f=$(ssh $O $H 'd=/media/fat/screenshots/X16; mkdir -p $d; old=$(ls -t $d | head -1); echo screenshot > /dev/MiSTer_cmd; for i in $(seq 180); do sleep 0.5; new=$(ls -t $d | head -1); if [ "$new" != "$old" ]; then sleep 0.5; echo $new; exit; fi; done; echo TIMEOUT' | tr -d '\r')
      if [ "$f" = TIMEOUT ]; then echo "screenshot timeout" >&2; exit 1; fi
      scp -q $O "$H:/media/fat/screenshots/X16/$f" "$2"; echo "$2" ;;
cmd)  ssh $O $H "$2" ;;
*)    sed -n '2,7p' "$0"; exit 2 ;;
esac
