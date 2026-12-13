"""A Zimodem stand-in for testing NETZIM without the card.

Behaves as Zimodem's command mode does (bozimmerman/Zimodem, zcommand.ino),
as far as NETDRV uses it, and makes real connections:

  * command lines end at CR or LF; several commands per line; results
    OK / ERROR / NO ANSWER / CONNECT n (ATV1 ATX1), or numbers (ATV0)
  * ATE ATV ATX ATQ ATR ATS0 ATS40 ATS45 ATF AT&K ATZ, ATI2
  * ATC"host:port" -> CONNECT n,  ATCn,  ATTn + n raw bytes,  ATH / ATHn,
    ATA<port> (listen), ATN0, AT+PING"host", AT&G"url"
  * the Commander X16 build: packets only flow once AT&K is given; in RTS/CTS
    mode they are pushed one at a time as "[ id length crc ]" EOLN + bytes,
    round robin over the connections; "NO CARRIER n" once one is closed and
    drained; a caller gets "CONNECT n" at once with ATS0=1
  * ATT with no connection does not take the bytes: they are read as commands

The serial side is two byte buffers: inp (from the X16) and out (to it); the
UART model moves bytes between them and the 65C02.
"""
import re
import socket
import urllib.error
import urllib.request

FCT_RTSCTS, FCT_NORMAL, FCT_AUTOOFF, FCT_MANUAL, FCT_DISABLED = range(5)
EOLNS = [b'\r', b'\r\n', b'\n\r', b'\n']


def crc8(data):
    crc = 0
    for b in data:
        for _ in range(8):
            mix = (crc ^ b) & 1
            crc >>= 1
            if mix:
                crc ^= 0x8C
            b >>= 1
    return crc


class Conn:
    def __init__(self, cid, sock, host, port, server_client=False):
        self.id, self.sock, self.host, self.port = cid, sock, host, port
        self.rx = bytearray()
        self.open = True
        self.was_connected = True
        self.answered = True
        self.server_client = server_client
        sock.setblocking(False)

    def fill(self):
        if not self.open or len(self.rx) > 8192:
            return
        try:
            d = self.sock.recv(4096)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            d = b''
        if d:
            self.rx += d
        else:
            self.open = False
            self.sock.close()

    def send(self, data):
        if self.open:
            self.sock.setblocking(True)
            try:
                self.sock.sendall(data)
            except OSError:
                pass
            self.sock.setblocking(False)

    def close(self):
        if self.open:
            self.open = False
            self.sock.close()


class Zimodem:
    def __init__(self, ip='127.0.0.1', dead=False):
        self.ip = ip
        self.dead = dead                # no modem at all
        self.inp = bytearray()
        self.out = bytearray()
        self.conns = []
        self.servs = []                 # (id, port, socket)
        self.next_id = 0
        self.current = None
        self.rr = 0
        self.lines = []                 # the command lines seen
        self.reset_settings()

    def reset_settings(self):
        self.echo = True
        self.numeric = False
        self.long = True
        self.quiet = False
        self.eoln = b'\r\n'
        self.ring_counter = 1
        self.bin_type = 0
        self.packet_size = 127
        self.fct = FCT_RTSCTS           # the X16 build's default
        self.packet_xon = False         # ... and no packets until AT&K

    # ---- output
    def put(self, b):
        self.out += b if isinstance(b, (bytes, bytearray)) else b.encode('latin-1')

    def respond(self, res):
        if res == 'IGNORE' or self.quiet:
            return
        if res == 'OK':
            self.put(b'0' if self.numeric else b'OK')
        elif res == 'ERROR':
            self.put(b'4' if self.numeric else b'ERROR')
        elif res == 'NOANSWER':
            self.put(b'8' if self.numeric else b'NO ANSWER')
        elif isinstance(res, tuple) and res[0] == 'CONNECT':
            self.connect_notice(res[1])
            return
        self.put(self.eoln)

    def connect_notice(self, cid):
        if self.numeric:
            self.put(b'1')
        else:
            self.put(b'CONNECT' + (b' %d' % cid if self.long else b''))
        self.put(self.eoln)

    # ---- the main loop, a slice at a time
    def poll(self):
        if self.dead:
            self.inp.clear()
            return
        self.serial_in()
        self.accept()
        for c in self.conns:
            c.fill()
        self.send_next_packet()

    def serial_in(self):
        while True:
            m = re.search(rb'[\r\n]', self.inp)
            if not m:
                return
            i = m.start()
            line = bytes(self.inp[:i])
            t = re.match(rb'(?i)\s*at\s*t\s*(\d+)\s*$', line)
            if t and self.current and self.current.open and len(self.inp) < i + 1 + int(t.group(1)):
                return                  # ATTn: the bytes are not all here yet
            del self.inp[:i + 1]
            if self.echo:
                self.put(line + self.eoln)
            if line.strip():
                self.lines.append(line)
                self.command(line.decode('latin-1'))

    # ---- doSerialCommand
    def command(self, s):
        low = s.lower()
        idx = low.find('at')
        if idx < 0:
            return
        i, n = idx + 2, len(s)
        while i < n:
            while i < n and s[i] in ' \t':
                i += 1
            if i >= n:
                break
            cmd = s[i].lower()
            i += 1
            sec = None
            value = None
            is_num = True
            dmods = ''
            if i < n:
                if cmd in '+$':
                    value, i = s[i:], n
                elif cmd in '&%':
                    sec = s[i].lower()
                    i += 1
            while value is None and i < n and s[i] in ' \t':
                i += 1
            if value is None and i < n:
                if s[i] == '"':
                    is_num = False
                    j = i + 1
                    while j < n and not (s[j] == '"' and s[j - 1] != '\\'):
                        j += 1
                    value, i = s[i + 1:j], min(j + 1, n)
                elif cmd in 'dcpatw':
                    while i < n and s[i].lower() in ',exprts+':
                        dmods += s[i].lower()
                        i += 1
                    while i < n and s[i] in ' \t':
                        i += 1
                    if i < n and s[i] == '"':
                        is_num = False
                        j = i + 1
                        while j < n and not (s[j] == '"' and s[j - 1] != '\\'):
                            j += 1
                        value, i = s[i + 1:j], min(j + 1, n)
                    else:
                        value, i = s[i:], n
                        is_num = all(c in '-0123456789' for c in value)
                else:
                    j = i
                    while j < n and not s[j].isalpha() and s[j] not in '&%+ ':
                        is_num = is_num and (s[j] == '-' or s[j].isdigit())
                        j += 1
                    value, i = s[i:j], j
            value = value or ''
            digits = ''.join(c for c in value if c.isdigit())
            vval = int(digits) if (is_num and value and digits) else 0
            res = self.do(cmd, sec, value, is_num, vval)
            if res != 'OK' or i >= n:
                self.respond(res)
            if res == 'ERROR':
                return

    def do(self, cmd, sec, value, is_num, vval):
        if cmd == 'z':
            self.hangup_all()
            self.no_listen()
            self.reset_settings()
            return 'OK'
        if cmd in 'evxq':
            if value and not is_num:
                return 'ERROR'
            if cmd == 'e':
                self.echo = vval > 0
            elif cmd == 'v':
                self.numeric = vval == 0
            elif cmd == 'x':
                self.long = vval > 0
            else:
                self.quiet = vval > 0
            return 'OK'
        if cmd == 'r':
            if not is_num or vval > 3:
                return 'ERROR'
            self.eoln = EOLNS[vval]
            return 'OK'
        if cmd == 's':
            if '=' in value:
                reg, v = value.split('=', 1)
                reg, v = int(reg or 0), int(v or 0)
                if reg == 0:
                    self.ring_counter = v
                elif reg == 40:
                    self.packet_size = max(1, v)
                elif reg == 45:
                    self.bin_type = v
            return 'OK'
        if cmd == 'f':
            if not is_num or vval > 4:
                return 'ERROR'
            self.fct = vval             # the X16 build leaves packetXOn alone
            if self.fct == FCT_MANUAL:
                self.packet_xon = False
            return 'OK'
        if cmd == '&':
            if sec == 'k':
                self.packet_xon = True
                self.fct = {0: 4, 1: 4, 2: 4, 3: 0, 6: 0, 4: 1, 5: 1}.get(vval, 4)
                return 'OK'
            if sec == 'g':
                return self.web_get(value)
            return 'OK'
        if cmd == 'i':
            if vval == 2:
                self.put(self.ip.encode() + self.eoln)
            return 'OK'
        if cmd == 'c':
            return self.do_connect(value, is_num, vval)
        if cmd == 't':
            return self.do_transmit(value, is_num, vval)
        if cmd == 'h':
            return self.do_hangup(value, is_num, vval)
        if cmd == 'a':
            return self.do_answer(vval)
        if cmd == 'n':
            if vval > 0 and is_num:
                for s in self.servs:
                    if s[0] == vval:
                        s[2].close()
                        self.servs.remove(s)
                        return 'OK'
                return 'ERROR'
            self.no_listen()
            return 'OK'
        if cmd == '+':
            if value.lower().startswith('ping'):
                host = value[4:].strip(' "')
                if not host:
                    return 'ERROR'
                try:
                    socket.gethostbyname(host)
                    return 'OK'
                except OSError:
                    return 'ERROR'
            return 'ERROR'
        return 'ERROR'

    def do_connect(self, value, is_num, vval):
        if not value:
            return 'ERROR' if self.current is None else 'IGNORE'
        if is_num:
            if vval == 0:
                for c in self.conns:
                    self.put(b'CONNECTED %d %s:%d' % (c.id, c.host.encode(), c.port) + self.eoln)
                return 'OK'
            for c in self.conns:
                if c.id == vval:
                    self.current = c
                    return 'OK'
            return 'ERROR'
        host, _, port = value.rpartition(':')
        if not host:
            host, port = value, '23'
        try:
            s = socket.create_connection((host, int(port)), timeout=5)
        except (OSError, ValueError):
            return 'NOANSWER'
        self.next_id += 1
        c = Conn(self.next_id, s, host, int(port))
        self.conns.append(c)
        self.current = c
        return ('CONNECT', c.id)

    def do_transmit(self, value, is_num, vval):
        c = self.current
        if c is None or not c.open:
            return 'ERROR'                # (the bytes stay: read as commands)
        if is_num and vval > 0:
            data = bytes(self.inp[:vval])
            del self.inp[:vval]
            if len(data) != vval:
                return 'ERROR'
            c.send(data)
        else:
            c.send(value.encode('latin-1') + b'\r\n')
        return 'OK'

    def do_hangup(self, value, is_num, vval):
        if not value:
            self.hangup_all()
            return 'OK'
        if is_num and vval == 0:
            if self.current is None:
                return 'ERROR'
            self.drop(self.current)
            return 'OK'
        for c in self.conns:
            if c.id == vval:
                self.drop(c)
                return 'OK'
        return 'ERROR'

    def drop(self, c):
        c.close()
        self.conns.remove(c)
        if self.current is c:
            self.current = self.conns[0] if self.conns else None

    def hangup_all(self):
        for c in self.conns:
            c.close()
        self.conns.clear()
        self.current = None

    def do_answer(self, vval):
        if vval <= 0:
            return 'OK'
        for s in self.servs:
            if s[1] == vval:
                return 'OK'
        ls = socket.socket()
        ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            ls.bind(('127.0.0.1', vval))
        except OSError:
            ls.close()
            return 'ERROR'
        ls.listen(4)
        ls.setblocking(False)
        self.next_id += 1
        self.servs.append((self.next_id, vval, ls))
        return 'OK'

    def no_listen(self):
        for s in self.servs:
            s[2].close()
        self.servs.clear()

    def web_get(self, url):
        try:
            with urllib.request.urlopen(url, timeout=10) as r:
                data = r.read()
        except (urllib.error.URLError, OSError, ValueError):
            return 'ERROR'
        # doWebDump: the whole file as one id-0 packet, then the result
        self.put(b'[ 0 %d %d ]' % (len(data), sum(data) & 0xFF) + self.eoln)
        self.put(data)
        return 'OK'

    def accept(self):
        for sid, port, ls in self.servs:
            try:
                s, addr = ls.accept()
            except (BlockingIOError, InterruptedError):
                continue
            self.next_id += 1
            c = Conn(self.next_id, s, addr[0], port, server_client=True)
            self.conns.append(c)
            rings = (self.ring_counter - 1) if self.ring_counter > 0 else 5
            if rings > 0:
                c.answered = False      # (ringing is not modelled further)
                self.put(b'RING' + self.eoln)
            else:
                self.connect_notice(c.id)

    # ---- sendNextPacket, in RTS/CTS mode with packets flowing
    def send_next_packet(self):
        if not self.packet_xon or self.fct not in (FCT_RTSCTS, FCT_DISABLED) or len(self.out) > 64:
            return
        n = len(self.conns)
        for k in range(n):
            c = self.conns[(self.rr + k) % n]
            if c.rx and c.answered:
                chunk = bytes(c.rx[:self.packet_size])
                del c.rx[:len(chunk)]
                self.put(b'[ %d %d %d ]' % (c.id, len(chunk), crc8(chunk)) + self.eoln + chunk)
                self.rr = (self.rr + k + 1) % max(1, len(self.conns))
                return
            if not c.open and c.was_connected and not c.rx:
                c.was_connected = False
                if c.answered and not self.quiet:
                    self.put(b'3' if self.numeric else b'NO CARRIER' + (b' %d' % c.id if self.long else b''))
                    self.put(self.eoln)
                if c.server_client:
                    self.conns.remove(c)
                    if self.current is c:
                        self.current = None
                    return


class UART:
    """One channel of a TL16C2550 with the modem on the far end.  With auto
    flow control (MCR AFE+RTS) the modem sends only while the receive FIFO is
    below the trigger level; without it bytes keep coming and the 16-byte FIFO
    overruns."""

    def __init__(self, modem, clock):
        self.m = modem
        self.clock = clock              # () -> seconds, for pacing the modem
        self.lcr = self.dll = self.dlm = self.ier = self.fcr = self.mcr = self.scr = 0
        self.fifo = bytearray()
        self.overruns = 0
        self.oe = False
        self.last = 0.0
        self.bad_baud = 0

    def trigger(self):
        return [1, 4, 8, 14][self.fcr >> 6]

    def service(self):
        now = self.clock()
        if now - self.last > 0.001:
            self.m.poll()
            self.last = now
        afe = (self.mcr & 0x22) == 0x22
        moved = 0
        while self.m.out and moved < 4:
            if afe and len(self.fifo) >= self.trigger():
                break
            b = self.m.out.pop(0)
            if len(self.fifo) >= 16:
                self.overruns += 1
                self.oe = True
                continue
            self.fifo.append(b)
            if afe:
                moved += 1

    def read(self, r):
        dlab = self.lcr & 0x80
        if r == 0:
            if dlab:
                return self.dll
            if self.fifo:
                return self.fifo.pop(0)
            return 0
        if r == 1:
            return self.dlm if dlab else self.ier
        if r == 2:
            return 0xC1 if self.fcr & 1 else 0x01
        if r == 3:
            return self.lcr
        if r == 4:
            return self.mcr
        if r == 5:
            self.service()
            v = 0x60 | (1 if self.fifo else 0) | (2 if self.oe else 0)
            self.oe = False
            return v
        if r == 6:
            return 0xB0
        return self.scr

    def write(self, r, v):
        dlab = self.lcr & 0x80
        if r == 0:
            if dlab:
                self.dll = v
            elif (self.dlm << 8 | self.dll) == 8 and (self.lcr & 0x3F) == 0x03:
                self.m.inp.append(v)
            else:
                self.bad_baud += 1      # the modem sees noise
                self.m.inp.append(0xFF)
        elif r == 1:
            if dlab:
                self.dlm = v
            else:
                self.ier = v
        elif r == 2:
            self.fcr = v
            if v & 2:
                self.fifo.clear()
        elif r == 3:
            self.lcr = v
        elif r == 4:
            self.mcr = v
        elif r == 7:
            self.scr = v
