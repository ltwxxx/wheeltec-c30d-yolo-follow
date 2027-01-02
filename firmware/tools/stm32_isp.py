#!/usr/bin/env python3
"""STM32F407 USART bootloader (AN3155) client for the WHEELTEC C30D board.

How the board is entered (found by experiment 2026-12-29):
  The board's USB Type-C port is a CH9102 USB-serial wired to the STM32 USART3.
  On macOS it enumerates as /dev/cu.usbserial-5CF00137421 (VID 1a86:55d4).
  Driving DTR=1, RTS=0 (after a reset transition) puts the STM32 into its
  ROM bootloader: 76800 baud, 8 data bits, EVEN parity, 1 stop bit (8E1).
  Sending 0x7F returns ACK 0x79.

CLI:
  python3 stm32_isp.py probe
  python3 stm32_isp.py dump  out.bin --addr 0x08000000 --len 0x100000
  python3 stm32_isp.py erase 0 1 2 3 4
  python3 stm32_isp.py flash firmware.bin --base 0x08000000
  python3 stm32_isp.py go 0x08000000
  python3 stm32_isp.py verify firmware.bin --base 0x08000000
"""
import argparse
import hashlib
import struct
import sys
import time

import serial

ACK = 0x79
NACK = 0x1F
BUSY = 0x76

# STM32F40xxx/41xxx flash sector sizes: 4 x 16K, 64K, 7 x 128K
SECTORS = [(0, 0x08000000, 0x4000), (1, 0x08004000, 0x4000), (2, 0x08008000, 0x4000),
           (3, 0x0800C000, 0x4000), (4, 0x08010000, 0x10000), (5, 0x08020000, 0x20000),
           (6, 0x08040000, 0x20000), (7, 0x08060000, 0x20000), (8, 0x08080000, 0x20000),
           (9, 0x080A0000, 0x20000), (10, 0x080C0000, 0x20000), (11, 0x080E0000, 0x20000)]


class ISPFail(Exception):
    pass


def hx(b):
    return b.hex(" ")


class STM32ISP:
    def __init__(self, port, baud=76800, verbose=True):
        self.port = port
        self.baud = baud
        self.s = None
        self.verbose = verbose

    # ---------- port handling ----------
    def open(self):
        self.s = serial.Serial(self.port, self.baud, parity=serial.PARITY_EVEN,
                               stopbits=1, timeout=0.15, write_timeout=1.0)
        self.s.dtr = True
        self.s.rts = True
        time.sleep(0.05)

    def close(self):
        if self.s:
            try:
                self.s.close()
            except Exception:
                pass
            self.s = None

    def _read_exact(self, n, timeout=1.0):
        end = time.time() + timeout
        d = b""
        while len(d) < n and time.time() < end:
            d += self.s.read(n - len(d))
        if len(d) < n:
            raise ISPFail("timeout reading %d bytes (got %d: %s)" % (n, len(d), hx(d)))
        return d

    def _ack(self, what="", timeout=1.5):
        end = time.time() + timeout
        got = b""
        while time.time() < end:
            c = self.s.read(1)
            if not c:
                continue
            v = c[0]
            got += c
            if v == ACK:
                return
            if v == NACK:
                raise ISPFail("NACK during %s" % what)
            if v == BUSY:
                continue
            # Unknown byte: keep scanning (could be leftover data)
        raise ISPFail("no ACK during %s (got %s)" % (what, hx(got)))

    def _cmd(self, cmd, what=""):
        self.s.write(bytes([cmd, cmd ^ 0xFF]))
        self._ack(what or ("cmd 0x%02x" % cmd))

    # ---------- bootloader entry ----------
    def sync(self):
        """Send the 0x7F autobaud byte and expect 0x79."""
        self.s.reset_input_buffer()
        self.s.write(b"\x7f")
        r = self.s.read(1)
        return r == b"\x79"

    def enter_bootloader(self, tries=24):
        """Try DTR/RTS transitions until the ROM bootloader answers 0x7F.

        Observed: after reset, DTR=1/RTS=0 is the bootloader state; the other
        DTR/RTS levels hold the MCU in reset or let it run normally.
        """
        self.open()
        for _ in range(3):
            if self.sync():
                return True
        combos = [(0, 0), (0, 1), (1, 0), (1, 1)]
        n = 0
        while n < tries:
            a = combos[n % 4]
            b = combos[(n // 4) % 4]
            n += 1
            self.s.dtr = bool(a[0])
            self.s.rts = bool(a[1])
            time.sleep(0.12)
            self.s.dtr = bool(b[0])
            self.s.rts = bool(b[1])
            time.sleep(0.05)
            if self.sync():
                if self.verbose:
                    print("[boot] ACK after transition %s -> %s" % (a, b))
                return True
        return False

    # ---------- bootloader commands ----------
    def get(self):
        self._cmd(0x00, "GET")
        n = self._read_exact(1)[0]
        d = self._read_exact(n + 1)
        self._ack("GET reply")
        return d[0], list(d[1:])

    def get_version(self):
        self._cmd(0x01, "GVR")
        d = self._read_exact(3)
        self._ack("GVR reply")
        return d

    def get_id(self):
        self._cmd(0x02, "GID")
        n = self._read_exact(1)[0]
        d = self._read_exact(n + 1)
        self._ack("GID reply")
        return d

    def read_memory(self, addr, length):
        out = b""
        while length > 0:
            n = min(256, length)
            self._cmd(0x11, "RM")
            a = struct.pack(">I", addr)
            self.s.write(a + bytes([a[0] ^ a[1] ^ a[2] ^ a[3]]))
            self._ack("RM addr")
            self.s.write(bytes([n - 1, (n - 1) ^ 0xFF]))
            self._ack("RM len")
            out += self._read_exact(n, timeout=1.5)
            addr += n
            length -= n
        return out

    def erase_pages(self, pages, timeout=60.0):
        if not pages:
            return
        self._cmd(0x44, "EE")  # Extended Erase
        buf = struct.pack(">H", len(pages) - 1)
        for p in pages:
            buf += struct.pack(">H", p)
        cs = 0
        for b in buf:
            cs ^= b
        self.s.write(buf + bytes([cs]))
        self._ack("erase wait", timeout=timeout)

    def mass_erase(self, timeout=60.0):
        self._cmd(0x44, "EE")
        self.s.write(b"\xff\xff\x00")
        self._ack("mass erase", timeout=timeout)

    def write_memory(self, addr, data):
        off = 0
        while off < len(data):
            chunk = data[off:off + 256]
            pad = (4 - len(chunk) % 4) % 4
            aligned = chunk + b"\xff" * pad
            self._cmd(0x31, "WM")
            a = struct.pack(">I", addr + off)
            self.s.write(a + bytes([a[0] ^ a[1] ^ a[2] ^ a[3]]))
            self._ack("WM addr")
            cs = len(aligned) - 1
            for b in aligned:
                cs ^= b
            self.s.write(bytes([len(aligned) - 1]) + aligned + bytes([cs]))
            self._ack("WM data", timeout=3.0)
            off += len(chunk)

    def go(self, addr):
        self._cmd(0x21, "GO")
        a = struct.pack(">I", addr)
        self.s.write(a + bytes([a[0] ^ a[1] ^ a[2] ^ a[3]]))
        self._ack("GO addr")


def cmd_probe(args):
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    print("bootloader ACK 0x79")
    gvr = isp.get_version()
    print("GVR bytes:", hx(gvr), "version=0x%02x" % gvr[0])
    ver, cmds = isp.get()
    print("bootloader version: 0x%02x" % ver)
    print("commands:", " ".join("0x%02x" % c for c in cmds))
    gid = isp.get_id()
    print("PID bytes:", hx(gid), "-> 0x%04x" % ((gid[0] << 8) | gid[1]))
    isp.close()
    return 0


def cmd_dump(args):
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    got = isp.read_memory(args.addr, args.len)
    isp.close()
    open(args.out, "wb").write(got)
    print("dumped %d bytes from 0x%08x -> %s  sha256=%s" % (
        len(got), args.addr, args.out, hashlib.sha256(got).hexdigest()))
    return 0


def cmd_erase(args):
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    pages = [int(x) for x in args.pages]
    print("erasing sectors", pages)
    isp.erase_pages(pages)
    print("erase OK")
    isp.close()
    return 0


def cmd_flash(args):
    data = open(args.file, "rb").read()
    if len(data) > 0x100000:
        print("file too large")
        return 1
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    # figure out which sectors to erase
    pages = []
    for num, start, size in SECTORS:
        if start < args.base + len(data) and start + size > args.base:
            pages.append(num)
    print("flashing %d bytes at 0x%08x, erasing sectors %s" % (len(data), args.base, pages))
    isp.erase_pages(pages)
    print("erase OK")
    isp.write_memory(args.base, data)
    print("write OK")
    isp.close()
    return 0


def cmd_verify(args):
    data = open(args.file, "rb").read()
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    got = isp.read_memory(args.base, len(data))
    isp.close()
    ok = got == data
    print("verify: %s (%d bytes, sha expected %s got %s)" % (
        "OK" if ok else "MISMATCH", len(data), hashlib.sha256(data).hexdigest()[:16],
        hashlib.sha256(got).hexdigest()[:16]))
    if not ok:
        for i in range(0, min(len(got), len(data))):
            if got[i] != data[i]:
                print("first diff at 0x%08x: expected %02x got %02x" % (
                    args.base + i, data[i], got[i]))
                break
        return 2
    return 0


def cmd_go(args):
    isp = STM32ISP(args.port)
    isp.open()
    if not isp.enter_bootloader():
        print("FAILED: no 0x79 ACK from bootloader")
        return 1
    isp.go(args.addr)
    print("GO 0x%08x OK" % args.addr)
    isp.close()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/cu.usbserial-5CF00137421")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("probe")
    p.set_defaults(func=cmd_probe)

    p = sub.add_parser("dump")
    p.add_argument("out")
    p.add_argument("--addr", type=lambda x: int(x, 0), default=0x08000000)
    p.add_argument("--len", type=lambda x: int(x, 0), default=0x100000)
    p.set_defaults(func=cmd_dump)

    p = sub.add_parser("erase")
    p.add_argument("pages", nargs="+")
    p.set_defaults(func=cmd_erase)

    p = sub.add_parser("flash")
    p.add_argument("file")
    p.add_argument("--base", type=lambda x: int(x, 0), default=0x08000000)
    p.set_defaults(func=cmd_flash)

    p = sub.add_parser("verify")
    p.add_argument("file")
    p.add_argument("--base", type=lambda x: int(x, 0), default=0x08000000)
    p.set_defaults(func=cmd_verify)

    p = sub.add_parser("go")
    p.add_argument("addr", nargs="?", type=lambda x: int(x, 0), default=0x08000000)
    p.set_defaults(func=cmd_go)

    args = ap.parse_args()
    sys.exit(args.func(args))


if __name__ == "__main__":
    main()
