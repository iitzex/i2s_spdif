#!/usr/bin/env python3
"""Reusable DirtyJTAG host transport + ECP5 ER1/ER2 access helpers.

Transport : DirtyJTAG USB protocol (VID:PID 1209:c0ca)
Bridge    : ECP5 JTAGG user instructions ER1 (0x32) / ER2 (0x38)

Requires pyusb (pip3 install pyusb).

Typical use:

    ecp5 = Ecp5Jtag(khz=6000)      # performs TAP reset
    print(hex(ecp5.idcode()))
    ecp5.select_channel(5)
    print(hex(ecp5.read_er1()))

NOTE: Ecp5Jtag performs a TAP reset on construction, which also resets the
FPGA-side channel register. Select the channel after construction / reset.
"""

import time

import usb.core
import usb.util

VID, PID = 0x1209, 0xC0CA
EP_OUT, EP_IN = 0x01, 0x82

CMD_STOP = 0x00
CMD_INFO = 0x01
CMD_FREQ = 0x02
CMD_XFER = 0x03
CMD_SETSIG = 0x04
CMD_GETSIG = 0x05

SIG_TCK = 1 << 1
SIG_TDI = 1 << 2
SIG_TDO = 1 << 3
SIG_TMS = 1 << 4
MASK = SIG_TCK | SIG_TMS | SIG_TDI

IR_IDCODE = 0xE0
IR_ER1 = 0x32
IR_ER2 = 0x38

IDCODE_LFE5U_25 = 0x41111043


class DirtyJTAGError(RuntimeError):
    """DirtyJTAG adapter missing or in an unusable state."""


def find_device():
    dev = usb.core.find(idVendor=VID, idProduct=PID)
    if dev is None:
        raise DirtyJTAGError("DirtyJTAG (1209:c0ca) not found")
    return dev


def reset_device():
    """Recover an adapter stuck after a failed JTAG session."""
    dev = find_device()
    dev.reset()
    time.sleep(0.2)


class DirtyJTAG:
    """Low-level DirtyJTAG TAP manipulation."""

    def __init__(self, khz=6000, dev=None):
        self.dev = dev if dev is not None else find_device()
        # macOS/pyusb reports a phantom kernel driver after an aborted
        # session; detaching then fails with "Access denied". Ignore it and
        # retry once after a USB reset, so a wedged adapter does not need a
        # physical replug.
        try:
            if self.dev.is_kernel_driver_active(0):
                self.dev.detach_kernel_driver(0)
        except usb.core.USBError:
            pass
        try:
            usb.util.claim_interface(self.dev, 0)
        except usb.core.USBError:
            self.dev.reset()
            time.sleep(0.5)
            usb.util.claim_interface(self.dev, 0)

        # An aborted session leaves response bytes queued in EP_IN, which
        # would be mistaken for this session's CMD_INFO reply. Drain until
        # the endpoint times out (20ms on an idle adapter).
        for _ in range(64):
            try:
                self.dev.read(EP_IN, 64, 20)
            except usb.core.USBError:
                break

        self.write([CMD_INFO, CMD_STOP])
        info = bytes(self.dev.read(EP_IN, 64, 1000))
        self.version = info[:7].decode("ascii", "replace").strip()
        if not self.version.startswith("DJTAG"):
            raise DirtyJTAGError("unexpected DirtyJTAG version: %r" % info[:16])

        khz = min(khz, 16000)
        self.write([CMD_FREQ, (khz >> 8) & 0xFF, khz & 0xFF, CMD_STOP])
        self.setsig(MASK, 0)

    def close(self):
        usb.util.release_interface(self.dev, 0)

    def write(self, data):
        self.dev.write(EP_OUT, bytes(data), 1000)

    def read(self, n):
        return bytes(self.dev.read(EP_IN, n, 1000))

    def setsig(self, mask, val):
        self.write([CMD_SETSIG, mask, val & mask, CMD_STOP])

    def tms_seq(self, bits):
        """Clock out a TMS sequence with TDI held low."""
        for bit in bits:
            val = SIG_TMS if bit else 0
            self.setsig(MASK, val)
            self.setsig(MASK, val | SIG_TCK)
            self.setsig(MASK, val)

    def tap_reset(self):
        """5+ TCK cycles with TMS high, then enter Run-Test/Idle."""
        for _ in range(7):
            self.setsig(MASK, SIG_TMS)
            self.setsig(MASK, SIG_TMS | SIG_TCK)
            self.setsig(MASK, SIG_TMS)
        self.setsig(MASK, 0)
        self.setsig(MASK, SIG_TCK)
        self.setsig(MASK, 0)

    @staticmethod
    def _pack(value, nbits):
        """JTAG is LSB first; DirtyJTAG expects bytes with bit7 sent first."""
        tx = bytearray((nbits + 7) // 8)
        for i in range(nbits):
            if (value >> i) & 1:
                tx[i // 8] |= 0x80 >> (i % 8)
        return tx

    @staticmethod
    def _unpack(rx, nbits):
        value = 0
        for i in range(nbits):
            if (rx[i // 8] >> (7 - (i % 8))) & 1:
                value |= 1 << i
        return value

    def scan(self, nbits, tdi_value=0):
        """Shift nbits in Shift-IR/Shift-DR, ending in Exit1 (TMS=1)."""
        n = nbits - 1                       # last bit clocked separately
        self.write([CMD_XFER, n] + list(self._pack(tdi_value, n)) + [CMD_STOP])
        value = self._unpack(self.read((n + 7) // 8), n)

        last = (tdi_value >> (nbits - 1)) & 1
        val = SIG_TMS | (SIG_TDI if last else 0)
        self.setsig(MASK, val)
        self.setsig(MASK, val | SIG_TCK)
        self.write([CMD_GETSIG, CMD_STOP])
        value |= ((self.read(1)[0] >> 3) & 1) << (nbits - 1)
        self.setsig(MASK, val)
        return value

    def _access(self, ir, nbits, tdi_value):
        """Idle -> Shift-IR -> Update-IR -> Shift-DR -> Update-DR -> Idle."""
        self.tms_seq([1, 1, 0, 0])          # Idle -> Shift-IR
        self.scan(8, ir)
        self.tms_seq([1, 0])                # Exit1-IR -> Update-IR -> Idle
        self.tms_seq([1, 0, 0])             # Idle -> Shift-DR
        dr = self.scan(nbits, tdi_value)
        self.tms_seq([1, 0])                # Exit1-DR -> Update-DR -> Idle
        return dr

    def read_reg(self, ir, nbits=32):
        return self._access(ir, nbits, 0)

    def write_reg(self, ir, nbits, value):
        return self._access(ir, nbits, value)


class Ecp5Jtag:
    """ECP5 user JTAG access on top of a DirtyJTAG transport."""

    def __init__(self, khz=6000, transport=None):
        self.jtag = transport if transport is not None else DirtyJTAG(khz)
        self.jtag.tap_reset()

    @property
    def version(self):
        return self.jtag.version

    def close(self):
        self.jtag.close()

    def idcode(self):
        return self.jtag.read_reg(IR_IDCODE, 32)

    def read_er1(self, bits=32):
        return self.jtag.read_reg(IR_ER1, bits)

    def write_er2(self, channel, enable=True):
        value = (0x80 if enable else 0) | (channel & 0x7F)
        return self.jtag.write_reg(IR_ER2, 8, value)

    def read_er2(self):
        return self.jtag.read_reg(IR_ER2, 8)

    def select_channel(self, channel):
        """Write channel (bit7 enable) and return the readback channel."""
        self.write_er2(channel)
        return self.read_er2() & 0x7F

    def read_channel(self, channel, bits=32):
        self.select_channel(channel)
        return self.read_er1(bits)
