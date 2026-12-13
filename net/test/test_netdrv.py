#!/usr/bin/env python3
"""NETDRV end to end on a PC, without the FPGA.

The real driver (NETDRV.PRG) runs on a small 65C02 (emu65.py) with the real
X16 ROM (its KERNAL jump table and variables, and the BASIC bank the
installer reads), and talks through an emulated NetBridge window -- with the
same one-word read cache as hdl/netbridge_window.sv -- to a shared-area file
served by the real helper (MiSTer_NetBridge helper/sockets.c, test build),
which makes real TCP connections and runs curl.

usage: python test_netdrv.py <sockets_test binary> <rom.bin> [NETDRV.PRG]

KERNAL calls are made from Python the way BASIC makes them (SETLFS, SETNAM,
OPEN, CHKIN, CHRIN, ...).  The KERNAL's own device code is not run: the
vectors the driver chains to are traps here.
"""
import http.server
import mmap
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from emu65 import CPU, C, Z  # noqa: E402

SIZE = 0x3000
DONE = 0x0E00           # return address of a call from Python
TRAPBASE = 0x0F00       # the KERNAL's own device routines, as traps
VECS = ['open', 'close', 'chkin', 'ckout', 'clrch', 'basin', 'bsout', 'stop', 'getin', 'clall', 'user', 'load', 'save']

fails = 0


def check(cond, what):
    global fails
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        fails += 1


class X16:
    def __init__(self, rom, area):
        self.ram = bytearray(0x10000)
        self.hi = {}
        self.rom = rom
        self.area = area
        self.ptr = 0
        self.cvalid = False
        self.ctag = 0
        self.cword = bytearray(8)
        self.fetches = 0
        self.screen = []
        self.memtop = 0x9F00
        self.stop_pressed = False
        self.traps = {}
        self.cpu = CPU(self.read, self.write)
        self.cpu.sp = 0xF0
        self.ram[0] = 1          # RAM bank
        self.ram[1] = 4          # ROM bank: BASIC, as while a program runs
        # BASIC's MEMSIZ / FRETOP (R48: $03E7-$03EA)
        self.ram[0x03E7:0x03EB] = bytes([0x00, 0x9F, 0x00, 0x9F])
        # the KERNAL vectors point at traps standing for its own routines
        for i, name in enumerate(VECS):
            a = TRAPBASE + i
            self.ram[0x031A + 2 * i] = a & 0xFF
            self.ram[0x031B + 2 * i] = a >> 8
            self.traps[a] = getattr(self, 'k_' + name, self.k_ok)
        self.traps[0xFFDE] = self.t_rdtim
        self.traps[0xFFE1] = self.t_stop
        self.traps[0xFF99] = self.t_memtop
        # the jump table: vectored entries go through the RAM vectors; the
        # variables are R48's (the driver finds them by reading the ROM)
        for entry, vec in [(0xFFC0, 0x031A), (0xFFC3, 0x031C), (0xFFC6, 0x031E), (0xFFC9, 0x0320),
                           (0xFFCC, 0x0322), (0xFFCF, 0x0324), (0xFFD2, 0x0326), (0xFFE4, 0x032A),
                           (0xFFE7, 0x032C), (0xFFD5, 0x0330)]:
            self.traps[entry] = (lambda v=vec: setattr(self.cpu, 'pc', self.ram[v] | self.ram[v + 1] << 8))
        self.traps[0xFFBA] = self.t_setlfs
        self.traps[0xFFBD] = self.t_setnam
        self.traps[0xFFB7] = self.t_readst

    def t_setlfs(self):
        self.ram[0x0290], self.ram[0x0292], self.ram[0x0291] = self.cpu.a, self.cpu.x, self.cpu.y
        self.rts()

    def t_setnam(self):
        self.ram[0x028F], self.ram[0x8A], self.ram[0x8B] = self.cpu.a, self.cpu.x, self.cpu.y
        self.rts()

    def t_readst(self):
        self.cpu.a = self.cpu.nz(self.ram[0x0287])
        self.rts()

    # ---- memory
    def read(self, a):
        if a < 0x9F00:
            return self.ram[a]
        if a < 0xA000:
            return self.io_read(a)
        if a < 0xC000:
            return self.hi.setdefault(self.ram[0], bytearray(0x2000))[a - 0xA000]
        bank = self.ram[1]
        if bank >= 16:
            return 0xFF
        return self.rom[bank * 0x4000 + a - 0xC000]

    def write(self, a, v):
        v &= 0xFF
        if a < 0x9F00:
            self.ram[a] = v
        elif a < 0xA000:
            self.io_write(a, v)
        elif a < 0xC000:
            self.hi.setdefault(self.ram[0], bytearray(0x2000))[a - 0xA000] = v

    # ---- the NetBridge window, as hdl/netbridge_window.sv behaves
    def io_read(self, a):
        r = a - 0x9FC0
        if r == 0:
            return self.ptr & 0xFF
        if r == 1:
            return self.ptr >> 8
        if r == 2:
            w = self.ptr >> 3
            if not self.cvalid or self.ctag != w:
                self.cword[:] = self.area[w * 8:w * 8 + 8]
                self.ctag, self.cvalid = w, True
                self.fetches += 1
            v = self.cword[self.ptr & 7]
            self.ptr = (self.ptr + 1) & 0x3FFF
            return v
        if r == 3:
            return 0x4E
        if r == 4:
            return 1
        return 0x9F           # open bus elsewhere

    def io_write(self, a, v):
        r = a - 0x9FC0
        if r == 0:
            self.ptr = (self.ptr & 0x3F00) | v
            self.cvalid = False
        elif r == 1:
            self.ptr = (self.ptr & 0xFF) | (v & 0x3F) << 8
            self.cvalid = False
        elif r == 2:
            if self.ptr < SIZE:
                self.area[self.ptr] = v
            if self.cvalid and self.ctag == self.ptr >> 3:
                self.cword[self.ptr & 7] = v
            self.ptr = (self.ptr + 1) & 0x3FFF

    # ---- traps
    def rts(self):
        lo = self.cpu.pull()
        self.cpu.pc = ((self.cpu.pull() << 8 | lo) + 1) & 0xFFFF

    def k_ok(self):
        self.cpu.p &= ~C
        self.rts()

    def k_bsout(self):
        self.screen.append(self.cpu.a)
        self.cpu.p &= ~C
        self.rts()

    def k_open(self):
        self.other_open = True
        self.cpu.p &= ~C
        self.rts()

    def t_rdtim(self):
        j = int(time.time() * 60) & 0xFFFFFF
        self.cpu.a, self.cpu.x, self.cpu.y = j & 0xFF, (j >> 8) & 0xFF, j >> 16
        self.rts()

    def t_stop(self):
        self.cpu.p = (self.cpu.p | Z) if self.stop_pressed else (self.cpu.p & ~Z)
        self.rts()

    def t_memtop(self):
        if self.cpu.p & C:
            self.cpu.x, self.cpu.y = self.memtop & 0xFF, self.memtop >> 8
        else:
            self.memtop = self.cpu.x | self.cpu.y << 8
        self.rts()

    # ---- calling
    def call(self, addr, a=0, x=0, y=0, carry=False, limit=50_000_000):
        cpu = self.cpu
        r = DONE - 1
        cpu.push(r >> 8)
        cpu.push(r & 0xFF)
        cpu.a, cpu.x, cpu.y = a, x, y
        cpu.p = (cpu.p | C) if carry else (cpu.p & ~C)
        cpu.pc = addr
        n = 0
        while cpu.pc != DONE:
            t = self.traps.get(cpu.pc)
            if t:
                t()
                continue
            cpu.step()
            n += 1
            if n > limit:
                raise RuntimeError("runaway at $%04X" % cpu.pc)
        return cpu.a, cpu.x, cpu.y, bool(cpu.p & C)

    def text(self):
        s = bytes(self.screen).decode('latin-1').replace('\r', '\n')
        self.screen.clear()
        return s

    # ---- the KERNAL as BASIC uses it
    def setnam(self, name):
        b = name.encode('latin-1')
        self.ram[0x0400:0x0400 + len(b)] = b
        self.call(0xFFBD, len(b), 0x00, 0x04)

    def setlfs(self, la, fa, sa):
        self.call(0xFFBA, la, fa, sa)

    def open(self, la, fa, sa, name=""):
        self.setlfs(la, fa, sa)
        self.setnam(name)
        a, _, _, c = self.call(0xFFC0)
        return c, a

    def st(self):
        return self.call(0xFFB7)[0]

    def close(self, la):
        return self.call(0xFFC3, la)[3]

    def chkin(self, la):
        return self.call(0xFFC6, 0, la)[3]

    def ckout(self, la):
        return self.call(0xFFC9, 0, la)[3]

    def clrchn(self):
        self.call(0xFFCC)

    def chrin(self):
        return self.call(0xFFCF)[0]

    def getin(self):
        return self.call(0xFFE4)[0]

    def chrout(self, c):
        return self.call(0xFFD2, c)

    def print_to(self, la, text):
        self.ckout(la)
        for ch in text.encode('latin-1'):
            self.chrout(ch)
        self.clrchn()

    def input_line(self, la):
        """INPUT#: CHRIN up to the CR"""
        self.chkin(la)
        out = bytearray()
        while True:
            c = self.chrin()
            if c == 0x0D:
                break
            out.append(c)
        st = self.st()
        self.clrchn()
        return out.decode('latin-1'), st

    def load(self, name, sa, addr=0x0801, flag=0):
        self.setlfs(1, 2, sa)
        self.setnam(name)
        a, x, y, c = self.call(0xFFD5, flag, addr & 0xFF, addr >> 8)
        return c, a, x | y << 8


def echo_server():
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", 0))
    s.listen(4)

    def run():
        while True:
            c, _ = s.accept()
            while True:
                d = c.recv(65536)
                if not d:
                    break
                if d.startswith(b"BYE"):
                    c.sendall(b"LINE ONE\rLINE TWO\r")
                    break
                c.sendall(d)
            c.close()
    threading.Thread(target=run, daemon=True).start()
    return s.getsockname()[1]


def http_server(root):
    class H(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *a, **k):
            super().__init__(*a, directory=root, **k)

        def log_message(self, *a):
            pass
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv.server_address[1]


def main():
    helper_exe, rom_path = sys.argv[1], sys.argv[2]
    prg_path = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'NETDRV.PRG')
    rom = open(rom_path, 'rb').read()
    prg = open(prg_path, 'rb').read()
    tmp = tempfile.mkdtemp()
    area_path = os.path.join(tmp, 'area.bin')
    with open(area_path, 'wb') as f:
        f.write(bytes(SIZE))
    f = open(area_path, 'r+b')
    area = mmap.mmap(f.fileno(), SIZE)

    def beat():                      # the window's heartbeat (hardware)
        b = 0
        while True:
            b = (b + 1) & 0xFF
            area[0x1F] = b
            time.sleep(0.005)
    threading.Thread(target=beat, daemon=True).start()

    m = X16(rom, area)
    load = prg[0] | prg[1] << 8
    m.ram[load:load + len(prg) - 2] = prg[2:]

    # no helper yet: the driver installs and says so
    m.call(0x080D)
    out = m.text()
    check('NOT RUNNING' in out, "install without a helper says so")
    check(m.ram[0x031A] | m.ram[0x031B] << 8 >= 0x9600, "OPEN vector hooked ($%04X)" % (m.ram[0x031A] | m.ram[0x031B] << 8))
    check(m.memtop == 0x9600, "KERNAL MEMTOP lowered to $%04X" % m.memtop)
    check(bytes(m.ram[0x03E7:0x03EB]) == bytes([0x00, 0x96, 0x00, 0x96]), "BASIC MEMSIZ/FRETOP lowered")
    check(bytes(area[0x18:0x1F]) == b"MiSTNet" and area[0] == 0xE7 and area[1] == 3, "area header written")
    c, a = m.open(15, 2, 15, "STATUS")
    line, st = m.input_line(15)
    check(line == "69,NO HELPER", "STATUS with no helper: %r" % line)
    m.close(15)

    helper = subprocess.Popen([helper_exe, area_path], stderr=subprocess.DEVNULL)
    try:
        t = time.time() + 5
        while area[0x0A] != 0xA5 and time.time() < t:
            time.sleep(0.01)
        # a second run: already resident, hooks again
        m.call(0x080D)
        out = m.text()
        check('RECONNECTED' in out, "second install: %r" % out.strip().split('\n')[-1])
        check(m.ram[0x0320 + 0] | m.ram[0x0321] << 8 >= 0x9600 and
              (m.ram[0x96 * 0 + 0x0322] | m.ram[0x0323] << 8) >= 0x9600, "vectors still ours")

        # channel 15
        c, a = m.open(15, 2, 15, "STATUS")
        check(not c, "OPEN 15,2,15,\"STATUS\"")
        line, st = m.input_line(15)
        check(line.startswith("00,OK,") and st & 0x40, "INPUT#15 -> %r (ST %02X)" % (line, st))
        line, st = m.input_line(15)
        check(line == "00,OK", "read again -> %r" % line)
        m.print_to(15, "RESOLVE LOCALHOST\r")
        line, st = m.input_line(15)
        check(line == "00,OK,127.0.0.1", "RESOLVE LOCALHOST -> %r" % line)
        m.print_to(15, "PING 127.0.0.1\r")
        line, st = m.input_line(15)
        check(line.startswith("00,OK,") and line.endswith(" MS"), "PING -> %r" % line)
        m.print_to(15, "FROB\r")
        line, st = m.input_line(15)
        check(line == "30,SYNTAX ERROR", "unknown command -> %r" % line)

        # TCP
        port = echo_server()
        c, a = m.open(2, 2, 0, "TCP:127.0.0.1:%d" % port)
        check(not c and m.st() == 0, "OPEN 2,2,0,\"TCP:127.0.0.1:%d\" (ST %02X)" % (port, m.st()))
        c, a = m.open(2, 2, 0, "TCP:127.0.0.1:%d" % port)
        check(c and a == 2, "OPEN of an open file number -> error %d" % a)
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
        # more than both rings
        data = bytes(0x20 + (i * 7) % 0x5F for i in range(3000))
        m.ckout(2)
        for ch in data:
            m.chrout(ch)
        m.clrchn()
        m.chkin(2)
        back = bytes(m.chrin() for _ in range(len(data)))
        m.clrchn()
        check(back == data, "3000 bytes out with CHROUT and back with CHRIN")
        m.print_to(2, "BYE\r")
        l1, st1 = m.input_line(2)
        l2, st2 = m.input_line(2)
        l3, st3 = m.input_line(2)
        check((l1, l2) == ("LINE ONE", "LINE TWO") and st3 & 0x40 and l3 == "",
              "INPUT# lines then end of data: %r %r %r ST %02X" % (l1, l2, l3, st3))
        check(not m.close(2), "CLOSE 2")

        c, a = m.open(3, 2, 0, "TCP:127.0.0.1:1")
        st = m.st()
        m.close(15)
        m.open(15, 2, 15)
        line, _ = m.input_line(15)
        check(not c and st & 0x80 and line == "63,CONNECTION REFUSED",
              "refused: ST %02X, channel 15 %r" % (st, line))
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
        # no secondary address (BASIC passes $FF): a data channel, not 15
        c, a = m.open(5, 2, 0xFF, "TCP:127.0.0.1:%d" % port)
        check(not c and m.st() == 0, "OPEN 5,2 (no secondary address) connects")
        # four sockets, a fifth is refused
        for la in (6, 7, 8):
            m.open(la, 2, 0, "TCP:127.0.0.1:%d" % port)
        c, a = m.open(9, 2, 0, "TCP:127.0.0.1:%d" % port)
        check(c and a == 1, "fifth connection -> TOO MANY FILES (%d)" % a)
        # CLALL closes them all
        m.call(0xFFE7)
        c, a = m.open(9, 2, 0, "TCP:127.0.0.1:%d" % port)
        check(not c, "after CLALL a socket is free again")
        m.close(9)

        # other devices pass through
        m.other_open = False
        c, a = m.open(1, 8, 0, "FILE")
        check(m.other_open and not c, "OPEN on device 8 goes to the KERNAL")

        # LOAD over HTTP
        root = os.path.join(tmp, 'www')
        os.makedirs(root)
        body = bytes((i * 13 + 5) & 0xFF for i in range(1000))
        with open(os.path.join(root, 'game.prg'), 'wb') as g:
            g.write(bytes([0x00, 0x30]) + body)
        big = bytes((i * 3) & 0xFF for i in range(9000))
        with open(os.path.join(root, 'big.bin'), 'wb') as g:
            g.write(bytes([0x00, 0xA0]) + big)
        hp = http_server(root)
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
        with open(os.path.join(root, 'huge.prg'), 'wb') as g:
            g.write(bytes([0x00, 0x90]) + bytes(0x1000))
        c, a, end = m.load("HTTP://127.0.0.1:%d/HUGE.PRG" % hp, 1)
        check(c and a == 16 and m.ram[0x9600:0x9607] == b"NETDRV1", "LOAD over the driver -> error %d, driver intact" % a)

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
        print("window fetches: %d" % m.fetches)
    finally:
        helper.terminate()
        helper.wait()
    print("PASS" if fails == 0 else "FAIL: %d" % fails)
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
