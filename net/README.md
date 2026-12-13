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

## Building and testing

`test/x16hw.sh` drives the core on a MiSTer from a PC for hardware tests: it types, presses OSD keys and takes screenshots over key-based SSH. It uses the uinput scripts from the C65_MiSTer repository.

```powershell
cl65 -t none -C netdrv.cfg -o NETDRV.PRG netdrv.s
```

`test/test_netdrv.py` runs the real `NETDRV.PRG` on a small 65C02 emulator, with no FPGA needed:

- It uses the X16 ROM (its jump table and variables are what the installer reads).
- The NetBridge window is emulated, including the core's read cache.
- The other end is the real helper, built for the PC (`helper/sockets.c` with `-DSK_TEST_MAIN`).
- The tests cover TCP echo, channel 15, failure codes, LOAD into HiRAM, STOP, and other devices passing through.

```powershell
python test/test_netdrv.py <sockets_test.exe> <rom.bin>
```

The X16 ROM is not part of this repository.
