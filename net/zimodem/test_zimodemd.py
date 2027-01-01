#!/usr/bin/env python3
"""Tests of zimodemd.Modem against local servers.  Run: python test_zimodemd.py"""
import os
import re
import socket
import threading
import time
import unittest
import zlib
from unittest import mock

import zimodemd
from zimodemd import Modem, crc8


class Server:
    """Accepts one connection at a time and hands it to fn."""
    def __init__(self, fn):
        self.s = socket.create_server(('127.0.0.1', 0))
        self.port = self.s.getsockname()[1]
        self.fn = fn
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            try:
                c, _ = self.s.accept()
            except OSError:
                return
            threading.Thread(target=self.one, args=(c,), daemon=True).start()

    def one(self, c):
        try:
            self.fn(c)
        finally:
            c.close()


def echo(c):
    while True:
        d = c.recv(4096)
        if not d:
            return
        c.sendall(d)


class T(unittest.TestCase):
    def setUp(self):
        self.m = Modem()

    def tearDown(self):
        self.m.hangup_all()
        self.m.no_listen()

    def take(self):
        b = bytes(self.m.out)
        self.m.out.clear()
        return b

    def cmd(self, s):
        self.m.feed(s if isinstance(s, bytes) else s.encode() + b'\r')
        return self.take()

    def until(self, pat, t=3):
        end, got = time.time() + t, b''
        while time.time() < end:
            self.m.poll()
            got += self.take()
            if re.search(pat, got, re.S):
                return got
            time.sleep(0.002)
        self.fail('no %r in %r' % (pat, got))

    def init(self):
        """What every Veranda network program sends first."""
        self.assertIn(b'OK', self.cmd('AT'))
        self.assertTrue(self.cmd('ATE0V1X1Q0&M&D').endswith(b'OK\r\n'))
        self.assertEqual(self.cmd('ATF3'), b'OK\r\n')
        self.assertEqual(self.cmd('ATS40=254S45=0S0=0'), b'OK\r\n')

    def next_packet(self, t=3):
        """XON until a packet with bytes in it, or a NO CARRIER."""
        end = time.time() + t
        while time.time() < end:
            self.m.feed(b'\x11')
            out = self.take()
            if b'NO CARRIER' in out:
                return None
            m = re.match(rb'\[ (\d+) (\d+) (\d+) \]\r\n', out)
            self.assertTrue(m, out)
            data = out[m.end():]
            self.assertEqual(len(data), int(m.group(2)))
            self.assertEqual(crc8(data), int(m.group(3)))
            if data:
                return data
            time.sleep(0.002)
        self.fail('no packet')

    def test_first_words(self):
        self.assertEqual(self.cmd('AT'), b'AT\r\nOK\r\n')       # echo is on at first
        self.init()
        self.assertEqual(self.cmd('AT'), b'OK\r\n')
        self.assertEqual(self.cmd('ATV0'), b'0\r\n')
        self.assertEqual(self.cmd('ATV1'), b'OK\r\n')
        out = self.cmd('ATI;ATI2')
        self.assertIn(b'Zimodem', out)
        self.assertRegex(self.cmd('ATI2'), rb'^\d+\.\d+\.\d+\.\d+\r\nOK\r\n$')
        self.assertEqual(self.cmd('AT+VPIC?'), b'ERROR\r\n')    # a stock card has none
        self.assertEqual(self.cmd('noise'), b'')
        self.assertEqual(self.cmd(b'ATX\x08E0\r\n'), b'OK\r\n') # backspace; LF alone is nothing

    def test_baud(self):
        rates = []
        self.m.set_baud = lambda b: rates.append((b, bytes(self.m.out)))
        self.cmd('ATE0')
        self.assertEqual(self.cmd('ATB57600'), b'OK\r\n')
        self.assertEqual(self.cmd('ATB57600'), b'OK\r\n')
        self.assertEqual(rates, [(57600, b'')])                 # changed first, then OK
        self.assertEqual(self.cmd('ATB12345'), b'ERROR\r\n')
        for line, want in ((b'ATB57600', 57600), (b'atE0V1b9600 ', 9600), (b'ATB7', None),
                           (b'ATC"b57600"', None), (b'ATDTB9600', None), (b'AT', None)):
            self.assertEqual(zimodemd.baud_command(line), want)

    @unittest.skipUnless(hasattr(os, 'fork') and hasattr(zimodemd.termios, 'B921600'), 'Linux only')
    def test_bridge(self):
        import pty, termios, threading, tty
        (xm, xs), (em, es) = pty.openpty(), pty.openpty()
        tty.setraw(xm), tty.setraw(em)
        threading.Thread(target=zimodemd.bridge, args=(os.ttyname(xs), os.ttyname(es), 115200), daemon=True).start()
        time.sleep(0.3)

        def rate():
            return termios.tcgetattr(xs)[4]

        def say(fd, data, other):
            os.write(fd, data)
            time.sleep(0.4)
            self.assertEqual(os.read(other, 100000), data)
        say(xm, b'AT\r', em), say(em, b'OK\r\n', xm)
        say(xm, b'ATB57600\r', em)
        self.assertEqual(rate(), termios.B57600)
        say(xm, b'AT+VMP3=921600\r', em)
        self.assertEqual(rate(), termios.B57600)        # not before the OK
        say(em, b'OK\r\n', xm)
        self.assertEqual(rate(), termios.B921600)
        say(xm, bytes(range(256)) * 8, em), say(em, bytes(range(256)) * 8, xm)

        def goodbye(seq, good=True):
            f = b'b' + bytes([seq]) + b'\0\0'
            return b'V' + f + (zlib.crc32(f) ^ (not good)).to_bytes(4, 'little')
        say(em, goodbye(7, good=False), xm)
        self.assertEqual(rate(), termios.B921600)       # (only looks like one)
        say(em, b'Vd' + goodbye(8)[:5], xm)             # the goodbye in two pieces
        self.assertEqual(rate(), termios.B921600)
        say(em, goodbye(8)[5:], xm)
        self.assertEqual(rate(), termios.B57600)
        say(xm, b'AT +VCHIP"5952,1,1:78"\r', em), say(em, b'CONNECT 1\r\n', xm)
        self.assertEqual(rate(), termios.B57600)
        # the X16 goes silent without a goodbye: the modem gives up, and so do we
        with mock.patch.dict(zimodemd.FAST_SILENCE, {b'VFILE': 1.5}):
            say(xm, b'AT+VFILE=460800,80\r', em), say(em, b'OK\r\n', xm)
            self.assertEqual(rate(), termios.B460800)
            time.sleep(0.7)
            say(xm, b'VL', em)
            time.sleep(0.7)
            self.assertEqual(rate(), termios.B460800)   # counted from its last byte
            time.sleep(1)
            self.assertEqual(rate(), termios.B57600)

    def test_fast(self):
        for line, want in ((b'AT+VMP3=921600', 921600), (b'at+vfile="460800,80"', 460800), (b'AT+VMP3?', None),
                           (b'AT+VMP3="http://x/9600"', None), (b'AT+VFILE=77', None)):
            if want is None or hasattr(zimodemd.termios, 'B%d' % want):
                self.assertEqual(zimodemd.fast_command(line), want)

    def test_crc(self):
        self.assertEqual(crc8(b'123456789'), 0xA1)              # CRC-8/MAXIM

    def test_manual_packets(self):
        body = os.urandom(5000)

        def http(c):
            c.recv(1000)
            c.sendall(body)
        s = Server(http)
        self.init()
        self.assertEqual(self.cmd('ATC"127.0.0.1:%d"' % s.port), b'CONNECT 1\r\n')
        self.assertEqual(self.cmd(b'\x11'), b'[ 1 0 0 ]\r\n')   # nothing yet
        time.sleep(0.05)
        self.m.poll()
        self.assertEqual(self.take(), b'')                      # nothing unasked for
        self.assertEqual(self.cmd(b'ATT18\rGET / HTTP/1.0\r\n\r\n'), b'OK\r\n')
        got, first = b'', None
        while True:
            p = self.next_packet()
            if p is None:
                break
            if first is None:
                first = p
                again = self.cmd('ATL0')                        # garbled? once more
                self.assertTrue(again.endswith(p))
            got += p
            self.assertLessEqual(len(p), 254)
        self.assertEqual(got, body)
        self.assertEqual(self.cmd('ATH0'), b'OK\r\n')
        self.assertEqual(self.cmd('ATH0'), b'ERROR\r\n')

    def test_transmit(self):
        s = Server(echo)
        self.init()
        self.cmd('ATC"127.0.0.1:%d"' % s.port)
        raw = bytes(range(256))                                 # CR, LF, XON, + ... as data
        self.assertEqual(self.cmd(b'ATT256\r' + raw[:100]), b'')
        self.assertEqual(self.cmd(raw[100:]), b'OK\r\n')
        got = b''
        while len(got) < 256:
            got += self.next_packet()
        self.assertEqual(got, raw)
        self.assertEqual(self.cmd(b'ATS42=%dT3\rabc' % crc8(b'abc')), b'OK\r\n')
        self.assertEqual(self.cmd(b'ATS42=%dT3\rabc' % (crc8(b'abc') ^ 1)), b'ERROR\r\n')
        self.assertEqual(self.next_packet(), b'abc')
        self.assertEqual(self.cmd('ATT"hi"'), b'OK\r\n')
        self.assertEqual(self.next_packet(), b'hi\r\n')

    def test_two_connections(self):
        s = Server(echo)
        self.init()
        for n in (1, 2):
            self.assertEqual(self.cmd('ATC"127.0.0.1:%d"' % s.port), b'CONNECT %d\r\n' % n)
        self.cmd(b'ATT1\rB')
        self.assertEqual(self.cmd('ATC1'), b'OK\r\n')
        self.cmd(b'ATT1\rA')
        time.sleep(0.05)
        self.assertEqual({self.next_packet(), self.next_packet()}, {b'A', b'B'})
        self.assertIn(b'CONNECTED 2 127.0.0.1', self.cmd('ATC0'))
        self.assertEqual(self.cmd('ATH2'), b'OK\r\n')
        self.assertEqual(self.cmd('ATH'), b'OK\r\n')
        self.assertEqual(self.cmd(b'\x11'), b'[ 0 0 0 ]\r\n')

    def test_refused(self):
        self.init()
        with socket.create_server(('127.0.0.1', 0)) as x:
            port = x.getsockname()[1]
        self.assertEqual(self.cmd('ATC"127.0.0.1:%d"' % port), b'NO ANSWER\r\n')
        self.assertEqual(self.cmd('ATCS"127.0.0.1:%d"' % port),
                         b'TLS ERROR 1 no connection\r\nNO ANSWER\r\n')
        self.assertEqual(self.cmd('ATC"no.such.host.invalid:80"'), b'NO ANSWER\r\n')
        plain = Server(lambda c: (c.recv(100), c.sendall(b'HTTP/1.0 400\r\n\r\n')))
        self.assertEqual(self.cmd('ATCS"127.0.0.1:%d"' % plain.port),
                         b'TLS ERROR 2 TLS handshake failed\r\nNO ANSWER\r\n')

    def test_listen(self):
        with socket.create_server(('127.0.0.1', 0)) as x:
            port = x.getsockname()[1]
        self.init()
        self.cmd('ATS0=1')
        self.assertEqual(self.cmd('ATA%d' % port), b'OK\r\n')
        with socket.create_connection(('127.0.0.1', port)) as c:
            self.assertIn(b'CONNECT 2', self.until(rb'CONNECT \d+'))
            c.sendall(b'hello')
            self.assertEqual(self.next_packet(), b'hello')
        self.assertIsNone(self.next_packet())
        self.assertEqual(self.cmd('ATN0'), b'OK\r\n')

    def test_dial_and_escape(self):
        s = Server(echo)
        self.cmd('ATE0')
        self.assertEqual(self.cmd('ATDT127.0.0.1:%d' % s.port), b'CONNECT 1\r\n')
        self.m.feed(b'ATI\r a+b ++')
        self.assertEqual(self.until(rb'\+\+$'), b'ATI\r a+b ++')
        time.sleep(1.0)
        self.m.feed(b'+++')
        self.assertEqual(self.until(rb'OK'), b'OK\r\n')
        self.assertEqual(self.cmd('ATO'), b'OK\r\n')
        self.m.feed(b'x')
        self.until(rb'x')

    def test_telnet(self):
        seen = bytearray()

        def tn(c):
            c.sendall(b'\xff\xfd\x18\xff\xfb\x01log\xff\xffin:\xff\xfa\x18\x01\xff')
            time.sleep(0.05)
            c.sendall(b'\xf0!')
            while True:
                d = c.recv(100)
                if not d:
                    return
                seen.extend(d)
        s = Server(tn)
        self.cmd('ATE0')
        self.cmd('ATDT127.0.0.1:%d' % s.port)
        self.assertEqual(self.until(rb'!'), b'log\xffin:!')
        self.assertEqual(bytes(seen), b'\xff\xfc\x18\xff\xfd\x01')

    def test_flowing_packets(self):
        """AT&K3, the way NETZIM uses the modem."""
        s = Server(lambda c: c.sendall(b'z' * 300))
        self.cmd('ATV1X1Q0R0S0=1S45=0&K3HN0E0')
        self.assertIn(b'CONNECT', self.cmd('ATC"127.0.0.1:%d"' % s.port))
        got = self.until(rb'NO CARRIER')
        self.assertEqual(got.count(b'z'), 300)
        self.assertEqual(len(re.findall(rb'\[ 1 127 \d+ \]\r', got)), 2)


class Rates(unittest.TestCase):
    """FindRate against an X16 that sends at the rates given, half a second
    apart (0: a pause of 5 s)."""
    def heard(self, ours, theirs):
        errors, now, clock = [0], [ours], [100.0]
        with mock.patch.object(zimodemd, 'line_errors', lambda fd: errors[0]), \
             mock.patch.object(zimodemd, 'termios', mock.Mock(), create=True), \
             mock.patch.object(zimodemd.time, 'sleep'), \
             mock.patch.object(zimodemd.time, 'monotonic', lambda: clock[0]):
            find = zimodemd.FindRate(0, lambda r: now.__setitem__(0, r))
            got = []
            for rate in theirs:
                for _ in range(2 if rate else 20):
                    clock[0] += 0.25
                    self.assertEqual(find.quiet(now[0]), now[0])
                if rate:
                    errors[0] += rate != now[0]
                    new = find.wrong(now[0])
                    self.assertIn(new, (None, now[0]))
                    got.append(new is None)
        return got

    def test_same_rate(self):
        self.assertEqual(self.heard(57600, [57600, 0, 57600]), [True, True])

    def test_steady(self):
        for ours, theirs in ((115200, 57600), (57600, 115200)):
            self.assertEqual(self.heard(ours, [theirs] * 5), [False] * 3 + [True] * 2)
            self.assertEqual(self.heard(ours, [theirs, 0, theirs]), [False, True])

    def test_starting_program(self):
        sweep = [57600, 115200, 230400, 38400, 19200]
        for ours in (115200, 57600):
            self.assertIn(True, self.heard(ours, sweep))
            self.assertIn(True, self.heard(ours, [57600, 0] + sweep)[1:])


@unittest.skipUnless(os.environ.get('ONLINE'), 'ONLINE=1 tests real servers')
class Online(T):
    def test_https(self):
        self.init()
        self.assertIn(b'CONNECT 1', self.cmd('ATCS"example.com:443"'))
        req = b'GET / HTTP/1.0\r\nHost: example.com\r\n\r\n'
        self.assertEqual(self.cmd(b'ATT%d\r' % len(req) + req), b'OK\r\n')
        got = b''
        while True:
            p = self.next_packet(10)
            if p is None:
                break
            got += p
        self.assertIn(b'200 OK', got)
        self.assertIn(b'Example Domain', got)
        self.assertEqual(self.cmd('AT+VTLS?').split(b'\r\n')[1], b'LAST 0 example.com OK')


if __name__ == '__main__':
    unittest.main()
