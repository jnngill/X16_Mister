# Networking for the X16 core

The network appears to BASIC as **device 2**. Ordinary `OPEN`, `PRINT#`, `GET#`,
`INPUT#`, `CLOSE` and `LOAD` work on TCP connections and web downloads. There
are no new keywords and no ROM changes.

Three parts make it work:

| Part | Where | What it does |
|---|---|---|
| NetBridge window | the core, `$9FC0-$9FC7` | a byte port onto a 12 KB area in the MiSTer's memory |
| `netbridge` helper (v3) | the MiSTer's Linux | holds the real sockets and runs `curl` ([MiSTer_NetBridge](https://github.com/jnngill/MiSTer_NetBridge), socket mode, `docs/SOCKETS.md`) |
| `NETDRV.PRG` | the X16 | hooks the KERNAL so device 2 is the network |

## Setup

1. Install MiSTer_NetBridge (helper v3 or later) and start it, the same way as for the other NetBridge cores.
2. In the core's OSD, set **Network ($9FC0)** to **On**.
3. On the X16, run `LOAD "NETDRV.PRG",8,1` and then `RUN`. The driver moves itself just below `$9F00` and lowers BASIC's top of memory by 2.25 KB.
   - You can run it again at any time, for example after a reset, and it reconnects.
   - If BASIC's top of memory is already lowered by another program, it refuses to install.

## BASIC

```basic
10 OPEN 15,2,15,"STATUS":INPUT#15,E,M$,IP$,H$:CLOSE 15
20 PRINT "MY ADDRESS: ";IP$
30 OPEN 2,2,0,"TCP:TELEHACK.COM:23"
40 IF ST AND 128 THEN OPEN 15,2,15:INPUT#15,E,M$:PRINT M$:END
50 GET#2,A$:IF A$<>"" THEN PRINT A$;
60 GET K$:IF K$<>"" THEN PRINT#2,K$;
70 IF (ST AND 64)=0 THEN 50
80 CLOSE 2
```

| File name | Opens |
|---|---|
| `"TCP:host:port"` | a connection (10 s timeout) |
| `"TCP::port"` | waits for one incoming connection on that port |
| `"HTTP://..."`, `"HTTPS://..."` | a download, read as a stream |

- **Up to four connections** can be open at once. A fifth gives `?TOO MANY FILES`.
- **Reading:**
  - `GET#` never waits; it returns `""` when nothing has arrived yet.
  - `INPUT#` waits for a CR. At the end of the data it returns, with ST bit 64 set. BASIC allows `INPUT#` only in a program, not in direct mode.
  - STOP breaks a wait (ST bit 2).
- **Writing:** `PRINT#` sends bytes as they are. There is no PETSCII conversion; use `CHR$(10)` and similar where a server wants ASCII line ends.
- **Names:** host names, URLs and commands are converted to ASCII. Letters typed normally become lowercase, and shifted letters become uppercase. So `LOAD "HTTP://HOST/GAME.PRG",2` typed without shift asks the server for `game.prg`.
- **Downloads:** `LOAD "HTTP://HOST/GAME.PRG",2` loads to BASIC's start, and `,2,1` loads to the file's own address. A load into banked RAM ($A000) continues into the next banks.
  - Use `BANK n` to choose the first bank, as in `BANK 1:LOAD "HTTP://HOST/DATA.BIN",2,1`, and to read the banks with `PEEK` afterwards. BASIC uses its own bank setting for `LOAD`, `PEEK` and `POKE`, so `POKE 0,n` has no effect on them.
  - As on a C64, a direct-mode `LOAD ...,2,1` sets BASIC's end-of-program pointer to the end of the load. Type `NEW` before using BASIC variables again, or the next statement fails with `?OUT OF MEMORY`.
- **HTTPS:** the helper uses Downloader's CA bundle (`Scripts/.config/downloader/cacert.pem`, kept current by update_all). Without it, it uses the system bundle.

### The command channel (secondary address 15)

`OPEN 15,2,15,"COMMAND"`, or `PRINT#15,"COMMAND"` on a channel that is already open, runs a command. `INPUT#15,E,M$,...` reads the reply. The reply comes in the format of a disk drive's error channel: `00,OK,...`.

| Command | Reply |
|---|---|
| `STATUS` | `00,OK,<MiSTer IP>,<host name>` |
| `RESOLVE <host>` | `00,OK,<address>` |
| `PING <host>` | `00,OK,<n> MS` |
| `RESET` | closes every connection |

After a failed OPEN (ST bit 128), channel 15 gives the reason:

| Code | Reason |
|---|---|
| 30 | syntax error |
| 62 | host not found |
| 63 | connection refused |
| 64 | timeout |
| 65 | network unreachable |
| 66 | download failed |
| 67 | address in use |
| 68 | connection lost |
| 69 | no helper |

## A real X16: NETZIM.PRG and a Zimodem card

`NETZIM.PRG` is the same driver built for a serial card, so the same BASIC programs run on a real Commander X16.

The card it is written for is the TexElec Commander X16 Serial & Network Card: a TL16C2550 UART plus an ESP32 running [Zimodem](https://github.com/bozimmerman/Zimodem). Any 16550-type UART wired to a Zimodem modem with RTS/CTS also works.

**Setup:**
1. Join the modem to your WiFi once, from a terminal program: `ATW"ssid,password"` then `AT&W`.
2. Leave the card at its defaults: the network port at `$9FE0` (IO7 low), 115200 baud, RTS/CTS.
3. On the X16, run `LOAD "NETZIM.PRG",8,1` and then `RUN`. BASIC's top of memory goes down to `$8900`, which costs 5.6 KB: about 4.5 KB is the driver, and 1 KB is a 256-byte receive buffer for each connection.

**How it talks to the modem:**
- The driver uses Zimodem's command mode with packets. On every install it sets the modem up with `ATE0V1Q0` and then `ATV1X1Q0R0S0=1S45=0&K3HN0`. If the modem doesn't answer, the driver tries `+++` first, in case the modem is still online from a terminal session.
- Flow control is RTS/CTS in hardware both ways: `AT&K3` on the modem, and auto-RTS/CTS on the UART. The modem waits while BASIC isn't reading, and nothing is lost.

**Differences from the MiSTer version:**

| | MiSTer (`NETDRV.PRG`) | Zimodem (`NETZIM.PRG`) |
|---|---|---|
| `STATUS` | `00,OK,<IP>,<host name>` | `00,OK,<IP>,ZIMODEM`; error 65 when the modem isn't on WiFi |
| `RESOLVE` | the address | `30,NOT SUPPORTED`: Zimodem has no DNS command |
| `PING` | round trip | the time for the modem's `AT+PING`, to about 17 ms |
| A failed `OPEN "TCP:..."` | 62 host not found, 63 refused, 64 timeout... | 63 `NO ANSWER` for all of them; Zimodem doesn't say which. 65 when the modem isn't on WiFi |
| `OPEN "TCP::port"` | | only one socket can wait for a caller at a time, because Zimodem's `CONNECT n` doesn't say which port was called |
| Downloads | streamed by the helper | `AT&G`: the modem fetches the whole file into its flash first, then sends it, so large files take a while to start. HTTPS works if the modem's firmware accepts the server's certificate |
| No hardware | 69 `NO HELPER` | 69 `NO MODEM` |

**Limits:**
- A connection whose data nobody reads holds up the others once its 256-byte buffer is full. The modem sends packets in turn, and the one at the front waits. So read every connection you open.
- A download blocks the modem until it has been sent. If BASIC stops reading a download for more than 10 seconds, Zimodem gives up on it and the rest is lost.
- A different card address or baud rate needs a rebuild: `--asm-define UART=$9F60`. The baud rate is the `DIVISOR` constant in `t_zimodem.inc`.

## Building and testing

`test/x16hw.sh` drives the core on a MiSTer from a PC for hardware tests: it types, presses OSD keys and takes screenshots over key-based SSH. It uses the uinput scripts from the C65_MiSTer repository.

```powershell
cl65 -t none -C netdrv.cfg -o NETDRV.PRG netdrv.s
```

```powershell
cl65 -t none -C netzim.cfg --asm-define ZIMODEM=1 -o NETZIM.PRG netdrv.s
```

`netdrv.s` holds the KERNAL hooks, which both builds share. The transport is `t_window.inc` (the NetBridge window) or `t_zimodem.inc` (Zimodem on a UART).

`test/test_netdrv.py` runs the real `NETDRV.PRG` on a small 65C02 emulator, with no FPGA needed:

- It uses the X16 ROM (its jump table and variables are what the installer reads).
- The NetBridge window is emulated, including the core's read cache.
- The other end is the real helper, built for the PC (`helper/sockets.c` with `-DSK_TEST_MAIN`).
- The tests cover TCP echo, channel 15, failure codes, LOAD into HiRAM, STOP, and other devices passing through.

```powershell
python test/test_netdrv.py <sockets_test.exe> <rom.bin>
```

`test/test_netzim.py` does the same for `NETZIM.PRG`, but on emulated hardware: a TL16C2550 with auto flow control, wired to `test/zimsim.py`.

- `zimsim.py` is a Zimodem stand-in that follows Zimodem's own command parser and packet sender (`zcommand.ino`). It makes real TCP connections and real HTTP fetches.
- On top of the MiSTer test's cases, it covers:
  - all 256 byte values through the packet parser;
  - two sockets read in reverse order;
  - a listener with a caller;
  - an HTTP stream followed by another command;
  - a modem left in a non-default state;
  - a missing card and a modem that doesn't answer.
- The run takes several minutes.

```powershell
python test/test_netzim.py <rom.bin>
```

The X16 ROM is not part of this repository.
