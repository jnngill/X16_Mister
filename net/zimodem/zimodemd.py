#!/usr/bin/env python3
"""zimodemd -- the X16 network card's Wi-Fi modem, for the MiSTer X16 core.

The X16 serial/network card carries an ESP32 running Zimodem.  The core has
the card's UARTs, wired to the MiSTer's serial port (/dev/ttyS1); this program
is the modem on the other end.  It answers Zimodem's AT commands and makes the
connections, TLS included, over the MiSTer's own network.  There is no Wi-Fi
to set up.

If a real Zimodem (an ESP32 or ESP8266 board) is plugged into the MiSTer's USB,
that is the modem instead, and this program only passes the bytes along.  To choose,
put one word in modem.cfg beside this file: builtin, usb or auto.

Written from the behaviour of Zimodem 4.0.3's command mode (bozimmerman/Zimodem
and veranda-x16/veranda-zimodem, Apache-2.0, zcommand.ino).  Not included: the
Veranda extras (AT+VPIC, VCHIP, VFILE, VMP3), SSH, SLIP/PPP, printer, Kermit
and IRC modes, and firmware updates.  They answer ERROR, as a stock card does.

  zimodemd.py daemon     run by user-startup.sh: takes the serial port while
                         the X16 core runs with UART mode "Modem"
  zimodemd.py serve DEV  be the modem on DEV now
  zimodemd.py bridge DEV USBDEV RATE   join DEV to the modem on USBDEV
"""
import os
import re
import select
import signal
import socket
import ssl
import struct
import subprocess
import sys
import time
import urllib.error
import urllib.request
import zlib

try:
    import fcntl
    import termios
except ImportError:                     # (the tests also run on Windows)
    fcntl = termios = None

VERSION = '4.0.3'
CORE = 'X16'
DEV = '/dev/ttyS1'
MODE_FLAG = '/tmp/uartmode4'            # MiSTer's /sbin/uartmode: "Modem"
FCT_RTSCTS, FCT_NORMAL, FCT_AUTOOFF, FCT_MANUAL, FCT_DISABLED = range(5)
EOLNS = [b'\r', b'\r\n', b'\n\r', b'\n']
MAX_COMMAND = 256
RATES = (115200, 57600, 38400, 19200, 9600, 4800, 2400, 1200, 300)
CONNECT_TIMEOUT = 10
RX_LIMIT = 65536                        # bytes held per connection

TLS_TEXT = {1: 'no connection', 2: 'TLS handshake failed',
            3: 'certificate not trusted', 4: 'certificate is for another name',
            5: 'certificate expired', 6: 'certificate not valid yet',
            7: 'TLS handshake timed out', 9: 'no plain connection to secure'}


def _crc_table():
    t = []
    for b in range(256):
        for _ in range(8):
            b = (b >> 1) ^ (0x8C if b & 1 else 0)
        t.append(b)
    return t


CRC = _crc_table()


def crc8(data):
    c = 0
    for b in data:
        c = CRC[c ^ b]
    return c


def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('192.0.2.1', 9))     # picks the route; nothing is sent
        return s.getsockname()[0]
    except OSError:
        return '0.0.0.0'
    finally:
        s.close()


class Conn:
    def __init__(self, cid, sock, host, port, server_client=False):
        self.id, self.sock, self.host, self.port = cid, sock, host, port
        self.rx = bytearray()
        self.open = True
        self.was_connected = True
        self.answered = True
        self.rings = 0
        self.next_ring = 0.0
        self.server_client = server_client
        self.telnet = False
        self.tn = b''                   # an unfinished telnet sequence
        self.packet_num = 0
        self.last = [(0, b''), (0, b'')]    # the last two packets: (number, bytes)
        self.blank = 0
        sock.settimeout(0)

    def fill(self):
        while self.open and len(self.rx) < RX_LIMIT:
            try:
                d = self.sock.recv(16384)
            except (BlockingIOError, InterruptedError, ssl.SSLWantReadError,
                    ssl.SSLWantWriteError):
                return
            except OSError:
                d = b''
            if not d:
                self.close()
                return
            self.rx += self.telnet_in(d) if self.telnet else d

    def telnet_in(self, d):
        """Strip telnet commands and refuse options, except binary and SGA."""
        d, self.tn = self.tn + d, b''
        out, i = bytearray(), 0
        while i < len(d):
            if d[i] != 255:
                out.append(d[i])
                i += 1
                continue
            if i + 1 >= len(d):
                break
            c = d[i + 1]
            if c == 255:
                out.append(255)
                i += 2
            elif 251 <= c <= 254:
                if i + 2 >= len(d):
                    break
                o = d[i + 2]
                if c == 253:            # DO: WILL for binary/SGA, else WON'T
                    self.send(bytes((255, 251 if o in (0, 3) else 252, o)), raw=True)
                elif c == 251:          # WILL: DO for binary/echo/SGA, else DON'T
                    self.send(bytes((255, 253 if o in (0, 1, 3) else 254, o)), raw=True)
                i += 3
            elif c == 250:
                e = d.find(b'\xff\xf0', i + 2)
                if e < 0:
                    break
                i = e + 2
            else:
                i += 2
        self.tn = d[i:] if len(d) - i < 1024 else b''
        return out

    def send(self, data, raw=False):
        if not self.open:
            return
        if self.telnet and not raw:
            data = data.replace(b'\xff', b'\xff\xff')
        try:
            self.sock.settimeout(CONNECT_TIMEOUT)
            self.sock.sendall(data)
            self.sock.settimeout(0)
        except OSError:
            self.close()

    def close(self):
        if self.open:
            self.open = False
            try:
                self.sock.close()
            except OSError:
                pass


class Modem:
    """Bytes from the X16 go into feed(), bytes for it collect in .out."""

    def __init__(self, set_baud=None):
        self.set_baud = set_baud
        self.baud = 115200
        self.out = bytearray()
        self.inp = bytearray()
        self.conns = []
        self.servs = []                 # [id, port, socket, telnet]
        self.next_id = 0
        self.current = None
        self.next_conn = None
        self.last_packet_id = 0
        self.verify = True
        self.verify_once = False
        self.last_tls = None
        self.stream = None              # the connection of ATD's stream mode
        self.plus, self.plus_t = 0, 0.0
        self.quiet_since = 0.0
        self.line = bytearray()
        self.prev_command = ''
        self.need = 0                   # raw bytes ATTn still waits for
        self.need_t = 0.0
        self.pending = None
        self.defaults()

    def defaults(self):
        self.echo = True
        self.numeric = False
        self.long = True
        self.quiet = False
        self.eoln = b'\r\n'
        self.ring_counter = 1
        self.bin_type = 0
        self.packet_size = 127
        self.fct = FCT_RTSCTS
        self.packet_xon = False         # the X16 build: none until AT&K or XON
        self.regs = {2: 43, 3: 13, 4: 10, 5: 8, 41: 0, 44: 0}

    # ---- output
    def put(self, b):
        self.out += b if isinstance(b, (bytes, bytearray)) else b.encode('latin-1', 'replace')

    def say(self, b):
        self.put(b)
        self.put(self.eoln)

    def respond(self, res):
        if self.quiet or res == 'IGNORE':
            return
        if res == 'CONNECT':
            self.connect_notice(self.current.id)
        else:
            self.say({'OK': ('0', 'OK'), 'ERROR': ('4', 'ERROR'),
                      'NOANSWER': ('8', 'NO ANSWER')}[res][0 if self.numeric else 1])

    def connect_notice(self, cid):
        if self.numeric:
            self.say('28' if self.long else '1')
        else:
            self.say('CONNECT' + (' %d' % (self.baud if self.regs[41] else cid) if self.long else ''))

    # ---- from the X16
    def feed(self, data):
        self.inp += data
        self.run_input()

    def run_input(self):
        while self.inp:
            if self.stream:
                self.stream_out()
                return
            if self.need:
                if len(self.inp) < self.need:
                    return
                n, self.need = self.need, 0
                data = bytes(self.inp[:n])
                del self.inp[:n]
                self.pending(data)
                continue
            c = self.inp.pop(0)
            if c in (self.regs[3], self.regs[4]):
                if self.echo:
                    self.put(self.eoln)
                if self.line:
                    s = self.line.decode('latin-1').strip()
                    self.line.clear()
                    self.command(s)
            elif c == 0:
                pass
            elif c in (17, 19) and self.fct in (FCT_AUTOOFF, FCT_MANUAL):
                self.packet_xon = c == 17
                if c == 17 and self.fct == FCT_MANUAL:
                    self.fill_all()
                    self.send_next_packet()
            elif c in (17, 19) and self.fct == FCT_NORMAL:
                self.packet_xon = c == 17
            else:
                if self.echo:
                    self.out.append(c)
                if c == self.regs[5] or (self.regs[5] == 8 and c in (20, 127)):
                    del self.line[-1:]
                    continue
                self.line.append(c)
                if self.line.lower() == b'a/':
                    self.line.clear()
                    self.command(self.prev_command)
                elif self.line == b'+++' and self.regs[2] == 43:
                    self.plus_t = time.monotonic()
                elif len(self.line) >= MAX_COMMAND:
                    s = self.line.decode('latin-1').strip()
                    self.line.clear()
                    self.command(s)

    # ---- the command line
    def command(self, s):
        low, n = s.lower(), len(s)
        i = low.find('at')
        if i < 0:
            return
        i += 2
        self.prev_command = s
        if i >= n:
            self.respond('OK')
            return
        crc = None
        while i < n:
            while i < n and s[i] in ' \t':
                i += 1
            if i >= n:
                self.respond('OK')
                return
            cmd = low[i]
            i += 1
            sec, mods, value, quoted = '', '', '', False
            if cmd in '+$':
                value, i = s[i:].strip(), n
            else:
                if cmd in '&%' and i < n:
                    sec = low[i]
                    i += 1
                while i < n and s[i] in ' \t':
                    i += 1
                if cmd in 'dcpatw':
                    while i < n and low[i] in ',exprts+':
                        mods += low[i]
                        i += 1
                    while i < n and s[i] in ' \t':
                        i += 1
                if i < n and s[i] == '"':
                    quoted = True
                    j = i + 1
                    while j < n and not (s[j] == '"' and s[j - 1] != '\\'):
                        j += 1
                    value, i = s[i + 1:j], min(j + 1, n)
                elif cmd in 'dcpatw':
                    value, i = s[i:], n
                else:
                    j = i
                    while j < n and not s[j].isalpha() and s[j] not in '&%+ ':
                        j += 1
                    value, i = s[i:j], j
            allowed = '0123456789-' + ('@,;' if cmd == 'd' else '')
            is_num = not (quoted and cmd not in 'dcpatw') and all(c in allowed for c in value)
            digits = re.sub(r'\D', '', value)
            num = int(digits) if is_num and digits else 0
            if cmd == 's' and value.startswith('42='):
                crc = int(re.sub(r'\D', '', value[3:]) or 0)
                res = 'OK'
            elif cmd == 't':
                res = self.transmit(value, is_num, num, mods, crc)
                crc = None
                if res == 'WAIT':
                    return              # answered when its bytes are in
            else:
                res = self.do(cmd, sec, value, is_num, num, mods)
            if res == 'OK' and crc is not None and i >= n:
                res = 'ERROR'           # S42 without a T
            if res != 'OK' or i >= n:
                self.respond(res)
            if res == 'ERROR':
                return

    def do(self, cmd, sec, value, is_num, num, mods):
        if cmd == 'z':
            self.hangup_all()
            self.no_listen()
            self.defaults()
            return 'OK'
        if cmd in 'evxq':
            if not is_num:
                return 'ERROR'
            on = num > 0
            if cmd == 'e':
                self.echo = on
            elif cmd == 'v':
                self.numeric = not on
            elif cmd == 'x':
                self.long = on
            else:
                self.quiet = on
            return 'OK'
        if cmd == 'r':
            if not is_num or num > 3:
                return 'ERROR'
            self.eoln = EOLNS[num]
            return 'OK'
        if cmd == 'f':
            if not is_num or num > 4:
                return 'ERROR'
            self.fct = num              # (the X16 build leaves packets as they were)
            if num == FCT_MANUAL:
                self.packet_xon = False
            return 'OK'
        if cmd == 's':
            return self.register(value)
        if cmd in 'my':
            return 'OK' if is_num else 'ERROR'
        if cmd == 'b':
            return self.do_baud(value, num)
        if cmd == 'i':
            return self.info(num)
        if cmd == 'c':
            return self.connect(value, is_num, num, mods)
        if cmd == 'd':
            return self.dial(value, is_num, num, mods)
        if cmd == 'h':
            return self.hangup(value, is_num, num)
        if cmd == 'l':
            return self.last_packet(value, is_num, num)
        if cmd == 'a':
            return self.answer(value, is_num, num, mods)
        if cmd == 'o':
            if num == 0:
                if not self.current or not self.current.open:
                    return 'ERROR'
                self.enter_stream(self.current)
                return 'OK'
            return self.dial(value, is_num, num, '')
        if cmd == 'n':
            if value and num > 0:
                for s in self.servs:
                    if s[0] == num:
                        s[2].close()
                        self.servs.remove(s)
                        break
            else:
                self.no_listen()
            return 'OK'
        if cmd == 'w':
            return self.wifi(value)
        if cmd == '+':
            return self.plus_command(value)
        if cmd == '&':
            return self.amp(sec, value, num)
        return 'ERROR'

    def register(self, v):
        m = re.match(r'(\d+)(?:=(-?\d+)|\?)?$', v)
        if not m:
            return 'ERROR'
        reg = int(m.group(1))
        if m.group(2) is None:
            self.say('%d' % {0: self.ring_counter, 40: self.packet_size,
                             45: self.bin_type}.get(reg, self.regs.get(reg, 0)))
            return 'OK'
        val = int(m.group(2))
        if reg == 0:
            self.ring_counter = val & 255
        elif reg == 40:
            if val < 1:
                return 'ERROR'
            self.packet_size = min(val, 4096)
        elif reg == 45:
            if not 0 <= val <= 6:
                return 'ERROR'
            self.bin_type = val
        else:
            self.regs[reg] = val
        return 'OK'

    def do_baud(self, value, num):
        if num not in RATES:
            return 'ERROR'
        if num != self.baud:            # the OK comes at the new rate
            self.baud = num
            if self.set_baud:
                self.set_baud(num)
        return 'OK'

    def info(self, n):
        if n == 0:
            self.put(self.eoln)
            self.say('Zimodem MiSTer Firmware v' + VERSION)
            self.say('zimodemd: the MiSTer is the modem')
            self.say('CONNECTED TO MiSTer (%s)' % local_ip())
            self.say('READY.')
        elif n == 2:
            self.say(local_ip())
        elif n == 3:
            self.say('MiSTer')
        elif n == 4:
            self.say(VERSION)
        elif n in (1, 5):
            self.say('X16:ATB%dE%dQ%dV%dX%dF%dR%dS0=%dS40=%dS45=%d' % (
                self.baud, self.echo, self.quiet, not self.numeric, self.long,
                self.fct, EOLNS.index(self.eoln), self.ring_counter,
                self.packet_size, self.bin_type))
        elif n == 6:
            self.say(':'.join('%02X' % 0 for _ in range(6)))
        else:
            return 'ERROR'
        return 'OK'

    def wifi(self, value):
        if value and not value.isdigit():
            return 'OK'                 # ATW"ssid,password": the MiSTer is online already
        self.say('MiSTer (0)')
        return 'OK'

    def amp(self, sec, value, num):
        if sec == 'k':
            self.fct = {3: FCT_RTSCTS, 6: FCT_RTSCTS, 4: FCT_NORMAL, 5: FCT_NORMAL}.get(num, FCT_DISABLED)
            self.packet_xon = True
            return 'OK'
        if sec == 'g':
            return self.web_get(value)
        if sec == 't':
            if not value:
                self.say(time.strftime('%m/%d/%Y %I:%M:%S %p'))
                return 'IGNORE'
            return 'OK'
        return 'OK'                     # &D &C &S &W &F ...: nothing to do here

    def plus_command(self, v):
        low = v.lower()
        if low.startswith('ping'):
            host = v[4:].strip(' "')
            if not host:
                return 'ERROR'
            try:
                r = subprocess.run(['ping', '-c', '1', '-W', '3', '--', host],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)
                return 'OK' if r.returncode == 0 else 'ERROR'
            except (OSError, subprocess.SubprocessError):
                return 'ERROR'
        if low == 'config':
            self.say('This modem is the MiSTer itself: there is no Wi-Fi to set up.')
            self.say('Address: ' + local_ip())
            return 'OK'
        if low.startswith('vtls'):
            a = low[4:].strip()
            if a == '?':
                self.say('VTLS 1.1 VERIFY=%d CLOCK=%d ROOTS=1 STARTTLS' % (self.verify, time.time() > 1.6e9))
                if self.last_tls is None:
                    self.say('LAST 0 - no TLS connection yet')
                else:
                    self.say('LAST %d %s %s' % self.last_tls)
            elif a in ('=0', '=1'):
                self.verify = a == '=1'
            elif a in ('=next0', '=next1'):
                self.verify_once = a == '=next0'
            elif a == '=starttls':
                return self.starttls()
            else:
                return 'ERROR'
            return 'OK'
        return 'ERROR'

    # ---- connections
    def tls_wrap(self, sock, host):
        ctx = ssl.create_default_context()
        if not self.verify or self.verify_once:
            ctx.check_hostname = False
            ctx.verify_mode = ssl.CERT_NONE
        self.verify_once = False
        code = 0
        try:
            s = ctx.wrap_socket(sock, server_hostname=host)
            self.last_tls = (0, host, 'OK')
            return s
        except ssl.SSLCertVerificationError as e:
            code = {10: 5, 9: 6, 62: 4, 64: 4}.get(e.verify_code, 3)
        except socket.timeout:
            code = 7
        except (OSError, ValueError):
            code = 2
        sock.close()
        self.tls_error(code, host)
        return None

    def tls_error(self, code, host):
        self.last_tls = (code, host, TLS_TEXT[code])
        self.say('TLS ERROR %d %s' % (code, TLS_TEXT[code]))

    def open_conn(self, value, mods):
        """host[:port], with the S (TLS), T (telnet) modifiers."""
        if '@' in value:
            return None                 # user@host is SSH
        host, port = value, 23
        m = re.match(r'(.*?):(\d+)', value)
        if m:
            host, port = m.group(1), int(m.group(2))
        try:
            s = socket.create_connection((host.strip(), port), timeout=CONNECT_TIMEOUT)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except (OSError, ValueError, OverflowError):
            if 's' in mods:
                self.tls_error(1, host.strip())
            return None
        if 's' in mods:
            s = self.tls_wrap(s, host.strip())
            if s is None:
                return None
        self.next_id += 1
        c = Conn(self.next_id, s, host.strip(), port)
        c.telnet = 't' in mods
        self.conns.append(c)
        self.current = c
        return c

    def starttls(self):
        c = self.current
        if not c or not c.open or isinstance(c.sock, ssl.SSLSocket):
            self.say('TLS ERROR 9 ' + TLS_TEXT[9])
            return 'ERROR'
        c.sock.settimeout(CONNECT_TIMEOUT)
        s = self.tls_wrap(c.sock, c.host)
        if s is None:
            c.open = False
            return 'ERROR'
        s.settimeout(0)
        c.sock = s
        return 'OK'

    def show(self, c):
        self.say('%s %d %s:%d' % ('CONNECTED' if c.open else 'NO CARRIER', c.id, c.host, c.port))

    def connect(self, value, is_num, num, mods):
        if not value:
            if self.current is None:
                return 'ERROR'
            self.show(self.current)
            return 'IGNORE'
        if is_num:
            if num == 0:
                for c in self.conns:
                    self.show(c)
                for s in self.servs:
                    self.say('LISTENING %d *:%d' % (s[0], s[1]))
                return 'OK'
            for c in self.conns:
                if c.id == num:
                    self.current = c
                    return 'OK'
            return 'ERROR'
        return 'CONNECT' if self.open_conn(value, mods) else 'NOANSWER'

    def dial(self, value, is_num, num, mods):
        if not value:
            if not self.current or not self.current.open:
                return 'ERROR'
            self.enter_stream(self.current)
            return 'OK'
        if is_num and '.' not in value:
            for c in self.conns:
                if c.id == num and c.open:
                    self.current = c
                    self.enter_stream(c)
                    return 'CONNECT'
            return 'ERROR'
        # ATDT host: the T means telnet here, as it does on the card
        c = self.open_conn(value, mods)
        if c is None:
            return 'NOANSWER'
        self.enter_stream(c)
        return 'CONNECT'

    def enter_stream(self, c):
        self.stream = c
        self.plus = 0
        self.quiet_since = time.monotonic()

    def transmit(self, value, is_num, num, mods, crc):
        c = self.current
        if c is None or not c.open:
            return 'ERROR'              # (its bytes stay, and are read as commands)

        def go(data, tail=b''):
            got = crc8(data)
            if crc is not None and got != crc:
                return 'ERROR'
            c.send(data + tail)
            if '+' in mods:
                self.say('%d' % got)
                return 'IGNORE'
            return 'OK'
        if is_num and num > 0:
            self.need, self.need_t = num, time.monotonic()
            self.pending = lambda d: self.respond(go(d))
            return 'WAIT'
        return go(value.encode('latin-1'), b'\r\n')

    def hangup(self, value, is_num, num):
        if not value:
            self.hangup_all()
            return 'OK'
        if is_num and num == 0:
            if self.current is None:
                return 'ERROR'
            self.drop(self.current)
            return 'OK'
        for c in self.conns:
            if c.id == num:
                self.drop(c)
                return 'OK'
        return 'ERROR'

    def drop(self, c):
        c.close()
        if c in self.conns:
            self.conns.remove(c)
        if self.next_conn is c:
            self.next_conn = None
        if self.stream is c:
            self.stream = None
        if self.current is c:
            self.current = self.conns[0] if self.conns else None

    def hangup_all(self):
        for c in list(self.conns):
            self.drop(c)
        self.current = None

    # ---- listening
    def answer(self, value, is_num, num, mods):
        if not value:
            for c in self.conns:
                if not c.answered:
                    c.answered = True
                    self.current = c
                    return 'CONNECT'
            return 'ERROR'
        if not is_num:
            return 'ERROR'
        if num <= 0 or any(s[1] == num for s in self.servs):
            return 'OK'
        ls = socket.socket()
        ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            ls.bind(('', num))
            ls.listen(4)
        except (OSError, OverflowError):
            ls.close()
            return 'ERROR'
        ls.setblocking(False)
        self.next_id += 1
        self.servs.append([self.next_id, num, ls, 't' in mods])
        return 'OK'

    def no_listen(self):
        for s in self.servs:
            s[2].close()
        self.servs.clear()

    def accept(self):
        for s in self.servs:
            try:
                sock, addr = s[2].accept()
            except OSError:
                continue
            self.next_id += 1
            c = Conn(self.next_id, sock, addr[0], s[1], server_client=True)
            c.telnet = s[3]
            self.conns.append(c)
            c.rings = (self.ring_counter - 1) if self.ring_counter > 0 else 5
            if c.rings > 0:
                c.answered = False
                c.next_ring = time.monotonic() + 3
                self.say('2' if self.numeric else 'RING')
            else:
                self.connect_notice(c.id)
        now = time.monotonic()
        for c in list(self.conns):
            if not c.answered and c.open and now > c.next_ring:
                c.rings -= 1
                c.next_ring = now + 3
                if c.rings > 0:
                    self.say('2' if self.numeric else 'RING')
                elif self.ring_counter > 0:
                    c.answered = True
                    self.connect_notice(c.id)
                else:
                    self.drop(c)

    def web_get(self, url):
        if url and '://' not in url:
            url = 'http://' + url
        if not re.match(r'https?://', url or '', re.I):
            return 'ERROR'
        try:
            with urllib.request.urlopen(url, timeout=CONNECT_TIMEOUT) as r:
                data = r.read(16 << 20)
        except (urllib.error.URLError, OSError, ValueError):
            return 'ERROR'
        self.say('[ 0 %d %d ]' % (len(data), sum(data) & 0xFF))
        self.put(data)
        return 'OK'

    # ---- packets to the X16
    def header(self, cid, num, size, crc):
        t, e = self.bin_type, self.eoln.decode()
        if t == 1:                      # hex
            self.say('[ %02X %02X %02X ]' % (cid, size, crc))
        elif t == 2:                    # decimal, a number a line
            self.say(e.join(['[', str(cid), str(size), str(crc), ']']))
        elif t == 3:                    # normal, no checksum
            self.say('[ %d %d ]' % (cid, size))
        elif t == 4:                    # with the packet number
            self.say('[ %d %d %d %d ]' % (cid, num, size, crc))
        elif t == 5:
            self.say('[ %02X %02X %02X %02X ]' % (cid, num, size, crc))
        elif t == 6:
            self.say(e.join(['[', str(cid), str(num), str(size), str(crc), ']']))
        else:
            self.say('[ %d %d %d ]' % (cid, size, crc))

    def packet(self, c, num, data):
        self.header(c.id, num, len(data), crc8(data))
        if self.bin_type in (1, 5):
            for i in range(0, len(data), 39):
                self.say(data[i:i + 39].hex().upper())
        elif self.bin_type in (2, 6):
            for b in data:
                self.say(str(b))
        else:
            self.put(data)

    def last_packet(self, value, is_num, num):
        if not is_num:
            return 'ERROR'
        which = 1 + (len(value) - len(value.lstrip('0')) if num else 0)
        cid = num or self.last_packet_id
        c = self.current if cid <= 0 else next((x for x in self.conns if x.id == cid), None)
        if c is None:
            return 'ERROR'
        if which > 2:
            self.header(c.id, 0, 0, 0)
        elif c.blank >= which:
            self.header(c.id, (c.packet_num - which) & 255, 0, 0)
        else:
            n, data = c.last[which - 1]
            if data:
                self.packet(c, n, data)
            else:
                self.header(c.id, n, 0, 0)
        return 'IGNORE'

    def send_next_packet(self):
        if not self.packet_xon or self.quiet and not self.conns:
            return
        n = len(self.conns)
        start = self.conns.index(self.next_conn) + 1 if self.next_conn in self.conns else 0
        for k in range(n):
            c = self.conns[(start + k) % n]
            if c.rx and c.answered:
                data = bytes(c.rx[:self.packet_size])
                del c.rx[:len(data)]
                num = c.packet_num
                c.packet_num = (num + 1) & 255
                c.last = [(num, data), (num, b'') if c.blank else c.last[0]]
                c.blank = 0
                self.next_conn = c
                self.last_packet_id = c.id
                self.packet(c, num, data)
                if self.fct in (FCT_AUTOOFF, FCT_MANUAL):
                    self.packet_xon = False
                return
            if not c.open and not c.rx:
                was, c.was_connected = c.was_connected, False
                self.next_conn = c
                if was and c.answered and not self.quiet:
                    self.say('3' if self.numeric else 'NO CARRIER' + (' %d' % c.id if self.long else ''))
                if c.server_client:
                    self.drop(c)
                if was or c not in self.conns:
                    # (manual mode: XON stays on, so an empty header follows)
                    return
        if self.fct == FCT_MANUAL:
            self.packet_xon = False
            c = self.conns[0] if self.conns else None
            self.header(c.id if c else 0, c.packet_num if c else 0, 0, 0)
            if c:
                c.packet_num = (c.packet_num + 1) & 255
            for c in self.conns:
                c.blank += 1

    # ---- stream mode (ATD): the line is the connection until +++
    def stream_out(self):
        data = bytes(self.inp)
        self.inp.clear()
        now = time.monotonic()
        if data.strip(b'+') == b'' and self.plus + len(data) <= 3 and \
                (self.plus or now - self.quiet_since > 0.9):
            self.plus += len(data)      # held back: may be the escape
            self.plus_t = now
        else:
            data = b'+' * self.plus + data
            self.plus = 0
            self.stream.send(data)
        self.quiet_since = now

    def stream_poll(self):
        c = self.stream
        if self.plus and time.monotonic() - self.plus_t > 0.9:
            if self.plus == 3:
                self.plus = 0
                self.stream = None
                self.respond('OK')
                return
            c.send(b'+' * self.plus)
            self.plus = 0
        room = 2048 - len(self.out)
        if c.rx and room > 0:
            self.put(c.rx[:room])
            del c.rx[:room]
        elif not c.open and not c.rx:
            self.stream = None
            self.drop(c)
            if not self.quiet:
                self.say('3' if self.numeric else 'NO CARRIER')

    # ---- the clock
    def fill_all(self):
        for c in self.conns:
            c.fill()

    def poll(self):
        now = time.monotonic()
        if self.need and now - self.need_t > 5 and not self.stream:
            self.need = 0               # ATTn's bytes never came
            self.inp.clear()
            self.respond('ERROR')
        if self.line == b'+++' and now - self.plus_t > 0.9:
            self.line.clear()
            if self.current:
                c = self.current
                if not self.quiet:
                    self.say('3' if self.numeric else 'NO CARRIER' +
                             (' %d %s:%d' % (c.id, c.host, c.port) if self.long else ''))
                self.drop(c)
        self.accept()
        self.fill_all()
        if self.stream:
            self.stream_poll()
        elif not self.need and len(self.out) < 512:
            self.send_next_packet()

    def fds(self):
        return ([c.sock for c in self.conns if c.open and len(c.rx) < RX_LIMIT] +
                [s[2] for s in self.servs])


# ---- the serial port -------------------------------------------------------
def open_serial(dev, baud=115200, flow=True):
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def setup(rate):
        sp = getattr(termios, 'B%d' % rate)
        # raw 8N1; CRTSCTS: the card's RTS holds our sending
        a = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL | (termios.CRTSCTS if flow else 0), 0, sp, sp, [0] * 32]
        termios.tcsetattr(fd, termios.TCSADRAIN, a)
    setup(baud)
    return fd, setup


def line_errors(fd):
    """Framing errors and breaks so far: the X16 is sending at another rate."""
    try:
        n = struct.unpack('20i', fcntl.ioctl(fd, 0x545D, b'\0' * 80))     # TIOCGICOUNT
        return n[6] + n[9]
    except OSError:
        return 0


X16_RATE = 57600            # what Veranda's programs try first


class FindRate:
    """Follows the X16's rate when it is not ours, as after a start, or a
    change of modem in the middle of a session: framing errors, so try the
    other usual rate. Not at once: Veranda's programs try once at 57600 when
    they open, and later at 57600, 115200 and other rates in turn, half a
    second apart, so staying put is heard by the second try. The change comes
    after a pause, or at the third miss (a program that keeps to one rate)."""
    PAUSE = 1.5

    def __init__(self, fd, setup):
        self.fd, self.setup, self.errors = fd, setup, line_errors(fd)
        self.misses = self.last = 0

    def change(self, rate):
        rate = 57600 if rate == 115200 else 115200
        self.misses = 0
        self.setup(rate)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.errors = line_errors(self.fd)
        return rate

    def wrong(self, rate):
        """After a read: the rate to use now if what was read is noise, or None."""
        if line_errors(self.fd) == self.errors:
            self.misses = 0
            return None
        time.sleep(0.03)                # the rest of what it is sending
        self.misses += 1
        self.last = time.monotonic()
        if self.misses == 3:
            return self.change(rate)
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.errors = line_errors(self.fd)
        return rate

    def quiet(self, rate):
        """Now and then: the rate to use from now on."""
        if self.misses and time.monotonic() - self.last > self.PAUSE:
            return self.change(rate)
        return rate


def serve(dev):
    fd, setup = open_serial(dev)
    termios.tcflush(fd, termios.TCIOFLUSH)

    def set_baud(rate):
        while modem.out:                # what is waiting goes at the old rate
            flush_out()
        termios.tcdrain(fd)
        time.sleep(0.5)                 # as Zimodem does: time for the X16 to change too
        setup(rate)

    def flush_out():
        try:
            # small writes keep the kernel's buffer short, so ATH takes effect
            waiting = struct.unpack('i', fcntl.ioctl(fd, termios.TIOCOUTQ, b'\0' * 4))[0]
            if modem.out and waiting < 512:
                n = os.write(fd, bytes(modem.out[:512]))
                if log:
                    log.write(b'%.3f > %r\n' % (time.time(), bytes(modem.out[:n])))
                del modem.out[:n]
        except BlockingIOError:
            pass
    modem = Modem(set_baud)
    modem.baud = X16_RATE
    setup(X16_RATE)
    find = FindRate(fd, setup)
    log = open(os.environ['ZIMODEM_LOG'], 'ab', 0) if os.environ.get('ZIMODEM_LOG') else None
    while True:
        r, _, _ = select.select([fd] + modem.fds(), [], [], 0.004 if modem.out else 0.02)
        if fd not in r:
            modem.baud = find.quiet(modem.baud)
        if fd in r:
            d = os.read(fd, 4096)
            if log:
                log.write(b'%.3f < %r\n' % (time.time(), d))
            rate = find.wrong(modem.baud)
            if rate:
                modem.baud = rate
            else:
                modem.feed(d)
        modem.run_input()
        modem.poll()
        flush_out()


# ---- a real modem on USB -----------------------------------------------------
def usb_modem():
    """(port, rate) of the first USB serial port where something answers AT."""
    for name in sorted(os.listdir('/dev')):
        if not re.match(r'tty(USB|ACM)\d+$', name) or port_users('/dev/' + name):
            continue
        try:
            fd, setup = open_serial('/dev/' + name, flow=False)
        except OSError:
            continue
        try:
            time.sleep(1)               # (some boards reset on open)
            for rate in RATES[:5] * 2:
                setup(rate)
                termios.tcflush(fd, termios.TCIOFLUSH)
                os.write(fd, b'\rAT\r')
                time.sleep(0.4)
                if select.select([fd], [], [], 0)[0] and \
                        re.search(rb'(OK|[\n\r]0)\r', os.read(fd, 4096)):
                    return '/dev/' + name, rate
        except OSError:
            pass
        finally:
            os.close(fd)
    return None


def baud_command(line):
    """The rate asked for by a command line like ATB57600, or None."""
    m = re.match(rb'\s*AT(?:[EVXQFR]\d*)*B(\d+)\s*$', line, re.I)
    return int(m.group(1)) if m and int(m.group(1)) in RATES else None


def fast_command(line):
    """The rate of AT+VMP3=rate or AT+VFILE=rate[,port] (radio, file share), or None.

    The modem says OK, then both ends use that rate until the session is over."""
    m = re.match(rb'\s*AT\s*\+(?:VMP3|VFILE)="?(\d+)(?:,\d+)?"?\s*$', line, re.I)
    rate = int(m.group(1)) if m else None
    return rate if rate and hasattr(termios, 'B%d' % rate) else None


# the modem ends a fast session by itself when the X16 has been silent this long
# (VMP3 5 s, VFILE 10 s; a little more, so that we are never first)
FAST_SILENCE = {b'VMP3': 5.5, b'VFILE': 10.5}


def says_goodbye(end):
    """Whether these 9 bytes are the modem's goodbye frame (V b seq, no payload, CRC-32).

    After it both ends go back to the rate the fast session began at."""
    return end[:2] == b'Vb' and end[3:5] == b'\0\0' and zlib.crc32(end[1:5]) == int.from_bytes(end[5:], 'little')


def bridge(dev, usb, rate):
    x16, x16_setup = open_serial(dev, rate)
    # no hardware flow control: boards use those lines to reset the chip
    esp, esp_setup = open_serial(usb, rate, flow=False)
    for fd in (x16, esp):
        termios.tcflush(fd, termios.TCIOFLUSH)
    log = open(os.environ['ZIMODEM_LOG'], 'ab', 0) if os.environ.get('ZIMODEM_LOG') else None
    to = {x16: bytearray(), esp: bytearray()}
    line = b''
    xrate = X16_RATE        # the X16's side (the modem's may differ)
    x16_setup(xrate)
    find = FindRate(x16, x16_setup)
    wanted = None           # a fast rate asked for, waiting for the modem's OK
    fast = False
    reply = b''
    tail = b''              # the end of what the modem said last
    heard = silence = 0     # when the X16 last spoke, and how long it may be silent

    def drain(fd):
        while to[fd]:
            select.select([], [fd], [])
            try:
                n = os.write(fd, bytes(to[fd][:512]))
                del to[fd][:n]
            except BlockingIOError:
                pass
        termios.tcdrain(fd)

    def fast_over():
        """The fast session has ended: the X16 is back at the old rate."""
        x16_setup(xrate)
        find.errors, find.misses = line_errors(x16), 0
    while True:
        w = [fd for fd in to if to[fd]]
        # (a slow X16 holds the modem back in the end)
        r, w, _ = select.select([x16, esp] if len(to[x16]) < 16384 else [x16], w, [], 0.25)
        if not fast and x16 not in r:
            xrate = find.quiet(xrate)
        if fast and x16 not in r and time.monotonic() - heard > silence:
            fast = False
            fast_over()
        for fd in r:
            d = os.read(fd, 4096)       # (unplugging raises OSError and ends us)
            if not d:
                return
            if log:
                log.write(b'%.3f %s %r\n' % (time.time(), b'<' if fd == x16 else b'>', d[:300]))
            if fd == esp:
                to[x16] += d
                if wanted:
                    reply = (reply + d)[-40:]
                    if b'ERROR' in reply:
                        wanted = None
                    elif b'OK\r' in reply:
                        drain(x16)
                        x16_setup(wanted)
                        fast, wanted, errors = True, None, line_errors(x16)
                        heard, tail = time.monotonic(), b''
                elif fast:
                    # (the last thing it sends; music must not wait for a search)
                    tail = (tail + d[-9:])[-9:]
                    if says_goodbye(tail):
                        drain(x16)      # it goes at the fast rate
                        fast = False
                        fast_over()
                continue
            if fast:
                heard = time.monotonic()
                if line_errors(x16) != errors:
                    # the X16 has gone back to the old rate, and these bytes are noise
                    fast = False
                    x16_setup(xrate)
                    termios.tcflush(x16, termios.TCIFLUSH)
                    find.errors = line_errors(x16)
                    line = b''
                else:
                    to[esp] += d
                continue
            now = find.wrong(xrate)
            if now:
                xrate, line = now, b''
                continue
            to[esp] += d
            line = (line + d)[-300:]
            end = re.search(rb'[\r\n]+$', line)
            if end:
                last = re.split(rb'[\r\n]+', line[:end.start()])[-1]
                line = b''
                wanted, reply = fast_command(last), b''
                if wanted:
                    silence = FAST_SILENCE[b'VFILE' if b'VFILE' in last.upper() else b'VMP3']
                new = baud_command(last)
                if new and (new != rate or new != xrate):
                    # the modem changes half a second after the command,
                    # and says OK at the new rate
                    rate = xrate = new
                    drain(esp)
                    time.sleep(0.1)     # tcdrain can miss the USB chip's own buffer
                    esp_setup(rate)
                    x16_setup(rate)
        for fd in w:
            try:
                n = os.write(fd, bytes(to[fd][:512]))
                del to[fd][:n]
            except BlockingIOError:
                pass


# ---- living with the MiSTer ------------------------------------------------
def read_file(p):
    try:
        with open(p) as f:
            return f.read().strip()
    except OSError:
        return ''


def port_users(dev):
    pids = []
    for p in os.listdir('/proc'):
        if p.isdigit() and int(p) != os.getpid():
            try:
                if any(os.readlink('/proc/%s/fd/%s' % (p, f)) == dev for f in os.listdir('/proc/%s/fd' % p)):
                    pids.append(int(p))
            except OSError:
                pass
    return pids


def midilinks():
    """The MidiLinks uartmode started, whether or not they have the port open yet."""
    return [int(p) for p in os.listdir('/proc') if p.isdigit() and
            read_file('/proc/%s/cmdline' % p).split('\0')[:2] == ['midilink', 'MENU']]


def daemon():
    """Swap in for MidiLink while the X16 core runs in UART mode "Modem".

    /sbin/uartmode restarts MidiLink as long as its flag file exists, so the
    flag goes first, then MidiLink, and then the flag comes back: the MiSTer
    still sees mode 4, and switching mode or core ends our server the way it
    ends MidiLink (fuser -k on the port)."""
    lock = open('/tmp/zimodemd.lock', 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit('zimodemd is already running')
    child = None

    def stop(*_):
        if child and child.poll() is None:
            child.terminate()
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    while True:
        if child and child.poll() is not None:
            child = None
            time.sleep(1)               # let uartmode finish its change
        x16 = read_file('/tmp/CORENAME') == CORE
        mode = os.path.exists(MODE_FLAG)
        if child and not (x16 and mode and not midilinks()):
            child.terminate()
            child.wait()
            child = None
        elif not child and x16 and mode:
            os.unlink(MODE_FLAG)
            # uartmode's loop sees the flag gone when MidiLink ends, and ends too
            quiet = end = time.monotonic()
            while time.monotonic() - quiet < 1.5 and time.monotonic() - end < 10:
                for pid in midilinks():
                    quiet = time.monotonic()
                    try:
                        os.kill(pid, signal.SIGTERM)
                    except OSError:
                        pass
                time.sleep(0.1)
            if read_file('/tmp/CORENAME') == CORE and not midilinks() and not any(
                    n.startswith('uartmode') for n in os.listdir('/tmp')):
                with open(MODE_FLAG, 'w') as f:
                    f.write('1\n')
                cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'modem.cfg')
                usb = usb_modem() if read_file(cfg) != 'builtin' else None
                if not usb and read_file(cfg) == 'usb':
                    print('no modem answers on USB', flush=True)
                    time.sleep(10)
                    continue
                kind = ['bridge', DEV, usb[0], str(usb[1])] if usb else ['serve', DEV]
                print(' '.join(kind), flush=True)
                child = subprocess.Popen([sys.executable, '-B', os.path.abspath(__file__)] + kind)
        time.sleep(1)


if __name__ == '__main__':
    if len(sys.argv) == 2 and sys.argv[1] == 'daemon':
        daemon()
    elif len(sys.argv) == 3 and sys.argv[1] == 'serve':
        serve(sys.argv[2])
    elif len(sys.argv) == 5 and sys.argv[1] == 'bridge':
        bridge(sys.argv[2], sys.argv[3], int(sys.argv[4]))
    else:
        sys.exit(__doc__)
