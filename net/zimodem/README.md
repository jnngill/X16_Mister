# zimodemd: the network card's modem on the MiSTer

Programs such as Veranda Web expect the Zimodem Wi-Fi modem of the X16's
serial/network card. `zimodemd.py` is that modem, using the MiSTer's own
network, or it passes the X16 through to a real Zimodem board on USB. The notes
at the top of the file say what is covered.

It takes the serial port over from MidiLink while the X16 core runs with UART
mode "Modem", and leaves it alone for every other core.

## Installing

Copy `zimodemd.py` to `/media/fat/linux/zimodem/`, and add this to
`/media/fat/linux/user-startup.sh`:

```sh
if [ -f /media/fat/linux/zimodem/zimodemd.py ]; then
    case "$1" in
        stop|restart) [ -f /tmp/zimodemd.pid ] && kill "$(cat /tmp/zimodemd.pid)" 2>/dev/null ;;
    esac
    case "$1" in
        start|restart) nohup python3 -B /media/fat/linux/zimodem/zimodemd.py daemon </dev/null >/tmp/zimodemd.log 2>&1 &
                       echo $! > /tmp/zimodemd.pid ;;
    esac
fi
```

`modem.cfg` beside it may hold one word: `auto` (the default: the USB board if
one answers, else the built-in modem), `builtin` or `usb`.

For debugging, start it with `ZIMODEM_LOG=file`. The log holds everything the
X16 sends, passwords included.

Tests: `python3 test_zimodemd.py`; with `ONLINE=1` also against real servers.
