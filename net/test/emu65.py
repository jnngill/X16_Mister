"""A small 65C02 for testing NETDRV: the documented 65C02 instruction set
(binary arithmetic only), with memory supplied by the caller as two
functions, read(addr) and write(addr, value)."""

N, V, U, B, D, I, Z, C = 0x80, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01


class CPU:
    def __init__(self, read, write):
        self.read, self.write = read, write
        self.a = self.x = self.y = 0
        self.sp = 0xFF
        self.p = U | I
        self.pc = 0
        self.cycles = 0
        self.ops = self._table()

    # ---- helpers
    def r16(self, a):
        return self.read(a) | self.read((a + 1) & 0xFFFF) << 8

    def r16zp(self, a):
        return self.read(a & 0xFF) | self.read((a + 1) & 0xFF) << 8

    def push(self, v):
        self.write(0x100 | self.sp, v & 0xFF)
        self.sp = (self.sp - 1) & 0xFF

    def pull(self):
        self.sp = (self.sp + 1) & 0xFF
        return self.read(0x100 | self.sp)

    def nz(self, v):
        v &= 0xFF
        self.p = (self.p & ~(N | Z)) | (v & N) | (0 if v else Z)
        return v

    def fetch(self):
        v = self.read(self.pc)
        self.pc = (self.pc + 1) & 0xFFFF
        return v

    def fetch16(self):
        lo = self.fetch()
        return lo | self.fetch() << 8

    # ---- addressing modes: return an effective address
    def m_imm(self):
        a = self.pc
        self.pc = (self.pc + 1) & 0xFFFF
        return a

    def m_zp(self):   return self.fetch()
    def m_zpx(self):  return (self.fetch() + self.x) & 0xFF
    def m_zpy(self):  return (self.fetch() + self.y) & 0xFF
    def m_abs(self):  return self.fetch16()
    def m_absx(self): return (self.fetch16() + self.x) & 0xFFFF
    def m_absy(self): return (self.fetch16() + self.y) & 0xFFFF
    def m_indx(self): return self.r16zp((self.fetch() + self.x) & 0xFF)
    def m_indy(self): return (self.r16zp(self.fetch()) + self.y) & 0xFFFF
    def m_zpi(self):  return self.r16zp(self.fetch())

    # ---- operations
    def adc(self, v):
        assert not (self.p & D), "decimal mode"
        s = self.a + v + (self.p & C)
        self.p &= ~(C | V)
        if s > 0xFF:
            self.p |= C
        if (~(self.a ^ v) & (self.a ^ s)) & 0x80:
            self.p |= V
        self.a = self.nz(s)

    def cmp(self, r, v):
        d = r - v
        self.p = (self.p & ~C) | (C if d >= 0 else 0)
        self.nz(d)

    def branch(self, cond):
        off = self.fetch()
        if cond:
            self.pc = (self.pc + (off - 256 if off & 0x80 else off)) & 0xFFFF

    def _table(self):
        t = {}
        modes = {'imm': self.m_imm, 'zp': self.m_zp, 'zpx': self.m_zpx, 'zpy': self.m_zpy,
                 'abs': self.m_abs, 'absx': self.m_absx, 'absy': self.m_absy,
                 'indx': self.m_indx, 'indy': self.m_indy, 'zpi': self.m_zpi}

        def alu(codes, fn):
            for code, m in zip(codes, ['imm', 'zp', 'zpx', 'abs', 'absx', 'absy', 'indx', 'indy', 'zpi']):
                t[code] = (lambda mm=modes[m]: fn(self.read(mm())))

        alu([0x69, 0x65, 0x75, 0x6D, 0x7D, 0x79, 0x61, 0x71, 0x72], self.adc)
        alu([0xE9, 0xE5, 0xF5, 0xED, 0xFD, 0xF9, 0xE1, 0xF1, 0xF2], lambda v: self.adc(v ^ 0xFF))
        alu([0x29, 0x25, 0x35, 0x2D, 0x3D, 0x39, 0x21, 0x31, 0x32], lambda v: setattr(self, 'a', self.nz(self.a & v)))
        alu([0x09, 0x05, 0x15, 0x0D, 0x1D, 0x19, 0x01, 0x11, 0x12], lambda v: setattr(self, 'a', self.nz(self.a | v)))
        alu([0x49, 0x45, 0x55, 0x4D, 0x5D, 0x59, 0x41, 0x51, 0x52], lambda v: setattr(self, 'a', self.nz(self.a ^ v)))
        alu([0xC9, 0xC5, 0xD5, 0xCD, 0xDD, 0xD9, 0xC1, 0xD1, 0xD2], lambda v: self.cmp(self.a, v))
        alu([0xA9, 0xA5, 0xB5, 0xAD, 0xBD, 0xB9, 0xA1, 0xB1, 0xB2], lambda v: setattr(self, 'a', self.nz(v)))

        for code, m in [(0xE0, 'imm'), (0xE4, 'zp'), (0xEC, 'abs')]:
            t[code] = (lambda mm=modes[m]: self.cmp(self.x, self.read(mm())))
        for code, m in [(0xC0, 'imm'), (0xC4, 'zp'), (0xCC, 'abs')]:
            t[code] = (lambda mm=modes[m]: self.cmp(self.y, self.read(mm())))
        for code, m in [(0xA2, 'imm'), (0xA6, 'zp'), (0xB6, 'zpy'), (0xAE, 'abs'), (0xBE, 'absy')]:
            t[code] = (lambda mm=modes[m]: setattr(self, 'x', self.nz(self.read(mm()))))
        for code, m in [(0xA0, 'imm'), (0xA4, 'zp'), (0xB4, 'zpx'), (0xAC, 'abs'), (0xBC, 'absx')]:
            t[code] = (lambda mm=modes[m]: setattr(self, 'y', self.nz(self.read(mm()))))

        for code, m in [(0x85, 'zp'), (0x95, 'zpx'), (0x8D, 'abs'), (0x9D, 'absx'), (0x99, 'absy'),
                        (0x81, 'indx'), (0x91, 'indy'), (0x92, 'zpi')]:
            t[code] = (lambda mm=modes[m]: self.write(mm(), self.a))
        for code, m in [(0x86, 'zp'), (0x96, 'zpy'), (0x8E, 'abs')]:
            t[code] = (lambda mm=modes[m]: self.write(mm(), self.x))
        for code, m in [(0x84, 'zp'), (0x94, 'zpx'), (0x8C, 'abs')]:
            t[code] = (lambda mm=modes[m]: self.write(mm(), self.y))
        for code, m in [(0x64, 'zp'), (0x74, 'zpx'), (0x9C, 'abs'), (0x9E, 'absx')]:
            t[code] = (lambda mm=modes[m]: self.write(mm(), 0))

        def bit(v, imm=False):
            if not imm:
                self.p = (self.p & ~(N | V)) | (v & (N | V))
            self.p = (self.p & ~Z) | (0 if self.a & v else Z)
        t[0x89] = lambda: bit(self.read(self.m_imm()), True)
        for code, m in [(0x24, 'zp'), (0x34, 'zpx'), (0x2C, 'abs'), (0x3C, 'absx')]:
            t[code] = (lambda mm=modes[m]: bit(self.read(mm())))

        def tsb(trb):
            def f(mm):
                a = mm()
                v = self.read(a)
                self.p = (self.p & ~Z) | (0 if self.a & v else Z)
                self.write(a, v & ~self.a & 0xFF if trb else v | self.a)
            return f
        t[0x04] = lambda: tsb(False)(self.m_zp)
        t[0x0C] = lambda: tsb(False)(self.m_abs)
        t[0x14] = lambda: tsb(True)(self.m_zp)
        t[0x1C] = lambda: tsb(True)(self.m_abs)

        # read-modify-write
        def rmw(fn, codes):
            acc, rest = codes[0], codes[1:]
            t[acc] = lambda: setattr(self, 'a', fn(self.a))
            for code, m in zip(rest, ['zp', 'zpx', 'abs', 'absx']):
                def f(mm=modes[m]):
                    a = mm()
                    self.write(a, fn(self.read(a)))
                t[code] = f

        def asl(v):
            self.p = (self.p & ~C) | (C if v & 0x80 else 0)
            return self.nz(v << 1)

        def lsr(v):
            self.p = (self.p & ~C) | (v & 1)
            return self.nz(v >> 1)

        def rol(v):
            c = self.p & C
            self.p = (self.p & ~C) | (C if v & 0x80 else 0)
            return self.nz(v << 1 | c)

        def ror(v):
            c = self.p & C
            self.p = (self.p & ~C) | (v & 1)
            return self.nz(v >> 1 | c << 7)
        rmw(asl, [0x0A, 0x06, 0x16, 0x0E, 0x1E])
        rmw(lsr, [0x4A, 0x46, 0x56, 0x4E, 0x5E])
        rmw(rol, [0x2A, 0x26, 0x36, 0x2E, 0x3E])
        rmw(ror, [0x6A, 0x66, 0x76, 0x6E, 0x7E])
        rmw(lambda v: self.nz(v + 1), [0x1A, 0xE6, 0xF6, 0xEE, 0xFE])
        rmw(lambda v: self.nz(v - 1), [0x3A, 0xC6, 0xD6, 0xCE, 0xDE])

        # branches
        for code, flag, val in [(0x10, N, 0), (0x30, N, 1), (0x50, V, 0), (0x70, V, 1),
                                (0x90, C, 0), (0xB0, C, 1), (0xD0, Z, 0), (0xF0, Z, 1)]:
            t[code] = (lambda f=flag, v=val: self.branch(bool(self.p & f) == bool(v)))
        t[0x80] = lambda: self.branch(True)

        # jumps
        def jsr():
            a = self.fetch16()
            r = (self.pc - 1) & 0xFFFF
            self.push(r >> 8)
            self.push(r)
            self.pc = a

        def rts():
            lo = self.pull()
            self.pc = ((self.pull() << 8 | lo) + 1) & 0xFFFF

        def rti():
            self.p = self.pull() | U
            lo = self.pull()
            self.pc = self.pull() << 8 | lo
        t[0x4C] = lambda: setattr(self, 'pc', self.fetch16())
        t[0x6C] = lambda: setattr(self, 'pc', self.r16(self.fetch16()))
        t[0x7C] = lambda: setattr(self, 'pc', self.r16((self.fetch16() + self.x) & 0xFFFF))
        t[0x20] = jsr
        t[0x60] = rts
        t[0x40] = rti

        def brk():
            raise RuntimeError("BRK at $%04X" % ((self.pc - 1) & 0xFFFF))
        t[0x00] = brk
        t[0xDB] = brk
        t[0xCB] = lambda: None

        # flags, transfers, stack
        def setp(mask, on):
            def f():
                self.p = (self.p | mask) if on else (self.p & ~mask)
            return f
        t[0x18] = setp(C, False); t[0x38] = setp(C, True)
        t[0x58] = setp(I, False); t[0x78] = setp(I, True)
        t[0xD8] = setp(D, False); t[0xF8] = setp(D, True)
        t[0xB8] = setp(V, False)
        t[0xEA] = lambda: None
        t[0xAA] = lambda: setattr(self, 'x', self.nz(self.a))
        t[0xA8] = lambda: setattr(self, 'y', self.nz(self.a))
        t[0x8A] = lambda: setattr(self, 'a', self.nz(self.x))
        t[0x98] = lambda: setattr(self, 'a', self.nz(self.y))
        t[0xBA] = lambda: setattr(self, 'x', self.nz(self.sp))
        t[0x9A] = lambda: setattr(self, 'sp', self.x)
        t[0xE8] = lambda: setattr(self, 'x', self.nz(self.x + 1))
        t[0xCA] = lambda: setattr(self, 'x', self.nz(self.x - 1))
        t[0xC8] = lambda: setattr(self, 'y', self.nz(self.y + 1))
        t[0x88] = lambda: setattr(self, 'y', self.nz(self.y - 1))
        t[0x48] = lambda: self.push(self.a)
        t[0xDA] = lambda: self.push(self.x)
        t[0x5A] = lambda: self.push(self.y)
        t[0x08] = lambda: self.push(self.p | B | U)
        t[0x68] = lambda: setattr(self, 'a', self.nz(self.pull()))
        t[0xFA] = lambda: setattr(self, 'x', self.nz(self.pull()))
        t[0x7A] = lambda: setattr(self, 'y', self.nz(self.pull()))
        t[0x28] = lambda: setattr(self, 'p', (self.pull() & ~B) | U)
        return t

    def step(self):
        op = self.fetch()
        f = self.ops.get(op)
        if f is None:
            raise RuntimeError("opcode $%02X at $%04X" % (op, (self.pc - 1) & 0xFFFF))
        f()
        self.cycles += 1
