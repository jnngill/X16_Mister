#!/usr/bin/env python3
"""NETZIM (NETDRV for Zimodem on a serial card) end to end on a PC.

The real driver runs on the 65C02 emulator with the real X16 ROM, as in
test_netdrv.py, but its hardware is a TL16C2550 channel at $9FE0 (zimsim.UART)
wired to a Zimodem stand-in (zimsim.Zimodem) that makes real TCP connections
and HTTP fetches.

usage: python test_netzim.py <rom.bin> [NETZIM.PRG]
"""
import os
import socket
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_netdrv as tn  # noqa: E402
from test_netdrv import check, http_server  # noqa: E402
from zimsim import UART, Zimodem  # noqa: E402

BASE = 0x9FE0
RES = 0x8900


class X16Z(tn.X16):
    def __init__(self, rom):
        super().__init__(rom, None)
        self.uart = None

    def io_read(self, a):
        if self.uart and BASE <= a < BASE + 8:
            return self.uart.read(a - BASE)
        return 0x9F                     # open bus

    def io_write(self, a, v):
        if self.uart and BASE <= a < BASE + 8:
            self.uart.write(a - BASE, v)


def echo_server():
    """as test_netdrv's, but each connection served on its own"""
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", 0))
    s.listen(8)

    def serve(c):
        while True:
            d = c.recv(65536)
            if not d:
                break
            if d.startswith(b"BYE"):
                c.sendall(b"LINE ONE\rLINE TWO\r")
                break
            c.sendall(d)
        c.close()

    def run():
        while True:
            c, _ = s.accept()
            threading.Thread(target=serve, args=(c,), daemon=True).start()
    threading.Thread(target=run, daemon=True).start()
    return s.getsockname()[1]


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def channel15(m, cmd):
    m.print_to(15, cmd + "\r")
    return m.input_line(15)[0]


def main():
    rom = open(sys.argv[1], 'rb').read()
    prg_path = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'NETZIM.PRG')
    prg = open(prg_path, 'rb').read()
    tmp = tempfile.mkdtemp()

    m = X16Z(rom)
    load = prg[0] | prg[1] << 8
    m.ram[load:load + len(prg) - 2] = prg[2:]

    # no card: nothing is installed
    m.call(0x080D)
    out = m.text()
    check('NO SERIAL CARD AT $9FE0' in out, "no card: %r" % out.strip().split('\n')[-1])
    check((m.ram[0x031A] | m.ram[0x031B] << 8) < RES and m.memtop == 0x9F00, "no card: nothing hooked")

    # a card, but the modem does not answer
    m.uart = UART(Zimodem(dead=True), time.monotonic)
    t = time.time()
    m.call(0x080D, limit=500_000_000)
    out = m.text()
    check('DOES NOT ANSWER' in out, "silent modem: %r (%.1f s)" % (out.strip().split('\n')[-1], time.time() - t))
    check((m.ram[0x031A] | m.ram[0x031B] << 8) >= RES, "OPEN vector hooked ($%04X)" % (m.ram[0x031A] | m.ram[0x031B] << 8))
    check(m.memtop == RES, "KERNAL MEMTOP lowered to $%04X" % m.memtop)
    check(bytes(m.ram[0x03E7:0x03EB]) == bytes([0x00, RES >> 8, 0x00, RES >> 8]), "BASIC MEMSIZ/FRETOP lowered")
    u = m.uart
    check((u.dlm << 8 | u.dll) == 8 and u.lcr == 0x03 and u.mcr & 0x22 == 0x22 and u.fcr & 1,
          "UART: 115200 8N1, FIFOs, auto RTS/CTS (DL %d LCR %02X MCR %02X FCR %02X)" % (u.dlm << 8 | u.dll, u.lcr, u.mcr, u.fcr))
    m.open(15, 2, 15, "STATUS")
    line, st = m.input_line(15)
    check(line == "69,NO MODEM", "STATUS with no modem: %r" % line)
    m.close(15)

    # the modem, left in a state of its own: echo, numeric results, CR LF
    zm = Zimodem()
    zm.numeric = True
    m.uart = UART(zm, time.monotonic)
    m.call(0x080D, limit=500_000_000)
    out = m.text()
    check('RECONNECTED' in out, "second install: %r" % out.strip().split('\n')[-1])
    check(not zm.echo and not zm.numeric and zm.eoln == b'\r' and zm.packet_xon and zm.fct == 0 and zm.ring_counter == 1,
          "modem set up: %r" % [ln.decode() for ln in zm.lines])

    # channel 15
    c, a = m.open(15, 2, 15, "STATUS")
    line, st = m.input_line(15)
    check(not c and line == "00,OK,127.0.0.1,ZIMODEM" and st & 0x40, "STATUS -> %r (ST %02X)" % (line, st))
    line = channel15(m, "RESOLVE LOCALHOST")
    check(line == "30,NOT SUPPORTED", "RESOLVE -> %r" % line)
    line = channel15(m, "PING 127.0.0.1")
    check(line.startswith("00,OK,") and line.endswith(" MS"), "PING -> %r" % line)
    line = channel15(m, "PING NO.SUCH.HOST.INVALID")
    check(line == "62,NO REPLY", "PING of no host -> %r" % line)
    line = channel15(m, "FROB")
    check(line == "30,SYNTAX ERROR", "unknown command -> %r" % line)

    # TCP
    port = echo_server()
    c, a = m.open(2, 2, 0, "TCP:127.0.0.1:%d" % port)
    check(not c and m.st() == 0, "OPEN 2,2,0,\"TCP:127.0.0.1:%d\" (ST %02X)" % (port, m.st()))
    check(zm.lines[-1] == b'ATC"127.0.0.1:%d"' % port, "sent as %r" % zm.lines[-1])
    m.print_to(2, "HELLO\r")
    m.chkin(2)
    got = bytearray()
    t = time.time() + 5
    while len(got) < 6 and time.time() < t:
        ch = m.getin()
        if ch:
            got.append(ch)
    m.clrchn()
    check(got == b"HELLO\r", "GET# loop reads the echo: %r" % bytes(got))
    data = bytes(0x20 + (i * 7) % 0x5F for i in range(3000))
    m.ckout(2)
    for ch in data:
        m.chrout(ch)
    m.clrchn()
    m.chkin(2)
    back = bytes(m.chrin() for _ in range(len(data)))
    m.clrchn()
    check(back == data, "3000 bytes out with CHROUT and back with CHRIN")
    # every byte value, the parser's own characters included
    allb = bytes(range(256)) * 2
    m.ckout(2)
    for ch in allb:
        m.chrout(ch)
    m.clrchn()
    m.chkin(2)
    back = bytes(m.chrin() for _ in range(len(allb)))
    m.clrchn()
    check(back == allb, "all 256 byte values both ways")
    m.print_to(2, "BYE\r")
    l1, st1 = m.input_line(2)
    l2, st2 = m.input_line(2)
    l3, st3 = m.input_line(2)
    check((l1, l2) == ("LINE ONE", "LINE TWO") and st3 & 0x40 and l3 == "",
          "INPUT# lines then end of data: %r %r %r ST %02X" % (l1, l2, l3, st3))
    check(not m.close(2), "CLOSE 2")

    # two at once, read in the other order
    m.open(2, 2, 0, "TCP:127.0.0.1:%d" % port)
    m.open(3, 2, 0, "TCP:127.0.0.1:%d" % port)
    m.print_to(2, "FIRST SOCKET\r")
    m.print_to(3, "SECOND SOCKET\r")
    lb, _ = m.input_line(3)
    la, _ = m.input_line(2)
    check((la, lb) == ("FIRST SOCKET", "SECOND SOCKET"), "two sockets: %r %r" % (la, lb))
    m.close(2)
    m.close(3)

    c, a = m.open(3, 2, 0, "TCP:127.0.0.1:1")
    st = m.st()
    m.close(15)
    m.open(15, 2, 15)
    line, _ = m.input_line(15)
    check(not c and st & 0x80 and line == "63,NO ANSWER", "refused: ST %02X, channel 15 %r" % (st, line))
    m.chkin(3)
    ch = m.chrin()
    st = m.st()
    m.clrchn()
    check(ch == 0x0D and st & 0x40, "reading a failed connection: CR, ST %02X" % st)
    m.close(3)
    c, a = m.open(4, 2, 0, "FTP:X")
    line, _ = m.input_line(15)
    check(not c and m.st() & 0x80 and line == "30,SYNTAX ERROR", "bad name -> %r" % line)
    m.close(4)
    for la in (5, 6, 7, 8):
        m.open(la, 2, 0, "TCP:127.0.0.1:%d" % port)
    c, a = m.open(9, 2, 0, "TCP:127.0.0.1:%d" % port)
    check(c and a == 1, "fifth connection -> TOO MANY FILES (%d)" % a)
    m.call(0xFFE7)
    check(not zm.conns, "CLALL hangs them all up at the modem")
    c, a = m.open(9, 2, 0, "TCP:127.0.0.1:%d" % port)
    check(not c, "after CLALL a socket is free again")
    m.close(9)
    m.open(15, 2, 15)                   # CLALL closed channel 15 too

    # a listener: a caller connects, talks, hangs up
    lp = free_port()
    c, a = m.open(3, 2, 0, "TCP::%d" % lp)
    check(not c and m.st() == 0 and zm.servs, "OPEN 3,2,0,\"TCP::%d\" listens" % lp)
    c, a = m.open(4, 2, 0, "TCP::%d" % free_port())
    line, _ = m.input_line(15)
    check(m.st() & 0x80 and line == "67,ADDRESS IN USE", "a second listener -> %r" % line)
    m.close(4)
    caller = socket.create_connection(('127.0.0.1', lp), timeout=5)
    caller.sendall(b"HI THERE\r")
    line, st = m.input_line(3)
    check(line == "HI THERE", "the caller's line: %r" % line)
    m.print_to(3, "WELCOME\r")
    got = b""
    t = time.time() + 5
    while not got.endswith(b"\r") and time.time() < t:
        got += caller.recv(100)
    check(got == b"WELCOME\r", "the caller gets PRINT#3: %r" % got)
    m.chkin(3)                          # the stopped listener is the next command
    m.getin()
    m.clrchn()
    check(b'ATN0' in zm.lines and not zm.servs, "listening stops once the caller is in")
    caller.close()
    line, st = m.input_line(3)
    check(line == "" and st & 0x40, "the caller hangs up: ST %02X" % st)
    m.close(3)

    # HTTP
    root = os.path.join(tmp, 'www')
    os.makedirs(root)
    with open(os.path.join(root, 'a.txt'), 'wb') as g:
        g.write(b"LINE A\rLINE B\r")
    body = bytes((i * 13 + 5) & 0xFF for i in range(1000))
    with open(os.path.join(root, 'game.prg'), 'wb') as g:
        g.write(bytes([0x00, 0x30]) + body)
    big = bytes((i * 3) & 0xFF for i in range(9000))
    with open(os.path.join(root, 'big.bin'), 'wb') as g:
        g.write(bytes([0x00, 0xA0]) + big)
    with open(os.path.join(root, 'huge.prg'), 'wb') as g:
        g.write(bytes([0x00, 0x80]) + bytes(0x1000))
    hp = http_server(root)
    c, a = m.open(4, 2, 0, "HTTP://127.0.0.1:%d/A.TXT" % hp)
    l1, _ = m.input_line(4)
    l2, _ = m.input_line(4)
    l3, st = m.input_line(4)
    check(not c and (l1, l2, l3) == ("LINE A", "LINE B", "") and st & 0x40,
          "OPEN \"HTTP://...\" reads as a stream: %r %r, ST %02X" % (l1, l2, st))
    m.close(4)
    line = channel15(m, "STATUS")
    check(line.startswith("00,OK,"), "a command after the download: %r" % line)
    c, a, end = m.load("HTTP://127.0.0.1:%d/GAME.PRG" % hp, 1)
    check(not c and end == 0x3000 + 1000 and bytes(m.ram[0x3000:0x3000 + 1000]) == body,
          "LOAD\"HTTP://...\",2,1 -> $3000-$%04X" % end)
    c, a, end = m.load("HTTP://127.0.0.1:%d/GAME.PRG" % hp, 0, 0x0801)
    check(not c and end == 0x0801 + 1000 and bytes(m.ram[0x0801:0x0801 + 1000]) == body,
          "LOAD\"HTTP://...\",2 -> $0801-$%04X" % end)
    m.ram[0] = 10
    c, a, end = m.load("HTTP://127.0.0.1:%d/BIG.BIN" % hp, 1)
    ok = (not c and end == 0xA000 + 9000 - 0x2000 and m.ram[0] == 11
          and bytes(m.hi[10][:0x2000]) == big[:0x2000] and bytes(m.hi[11][:9000 - 0x2000]) == big[0x2000:])
    check(ok, "LOAD into HiRAM runs on into the next bank (end $%04X, bank %d)" % (end, m.ram[0]))
    c, a, end = m.load("HTTP://127.0.0.1:%d/MISSING.PRG" % hp, 1)
    check(c and a == 4, "LOAD of a missing file -> error %d" % a)
    c, a, end = m.load("HTTP://127.0.0.1:%d/HUGE.PRG" % hp, 1)
    check(c and a == 16 and m.ram[RES:RES + 7] == b"NETDRV1", "LOAD over the driver -> error %d, driver intact" % a)
    line = channel15(m, "STATUS")
    check(line.startswith("00,OK,"), "a command after a cut-short download: %r" % line)

    # STOP while waiting for data
    c, a = m.open(2, 2, 0, "TCP:127.0.0.1:%d" % port)
    m.chkin(2)
    m.stop_pressed = True
    ch = m.chrin()
    m.stop_pressed = False
    st = m.st()
    m.clrchn()
    check(ch == 0x0D and st & 0x02, "STOP while INPUT# waits: CR, ST %02X" % st)
    m.close(2)

    line = channel15(m, "RESET")
    check(line == "00,OK" and not zm.conns and not zm.servs, "RESET -> %r" % line)
    check(m.uart.overruns == 0 and m.uart.bad_baud == 0, "no UART overruns (%d), no bytes at a wrong speed (%d)"
          % (m.uart.overruns, m.uart.bad_baud))
    print("PASS" if tn.fails == 0 else "FAIL: %d" % tn.fails)
    return 1 if tn.fails else 0


if __name__ == '__main__':
    sys.exit(main())
