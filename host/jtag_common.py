#!/usr/bin/env python3
"""Shared JTAGG connection helpers for the i2s_spdif diagnostics.

`dirtyjtag.py` is vendored in host/. Resolution order:

    1. host/ (same directory as this file) - the vendored copy
    2. $DIRTYJTAG_PATH - a directory containing dirtyjtag.py, or the file
       itself (override for trying a different version)
    3. <repo>/looptest - legacy fallback

The JTAG clock defaults to 6 MHz (DirtyJTAG); override with $DIRTYJTAG_KHZ.
This module holds only the transport layer (open/recover/select/read).
Channel decoding and CLI live in the callers (`jtag_watch.py`).

Fast path: DirtyJTAG2 firmware supports CMD_CLK (0x06, TMS/TDI + N pulses with
optional TDO readout) and packs multiple commands into one USB packet. Whole
select+read transactions are compressed into a single 64B USB packet
(1 OUT + 1 IN) instead of ~45 transactions, ~30x faster end to end.
TCK itself was never the bottleneck: 6 MHz shifts 32 bits in ~5 us.
open_jtag() probes the fast path once against the legacy IDCODE read and
falls back to legacy (`dirtyjtag.DirtyJTAG._access`) if it mismatches or errors.

Firmware constraints that shape the design (verified on DJTAG2 hardware):
- RX is per-USB-packet with a 64B buffer: a command stream must never span
  packets. All packet builders here stay <= 62B.
- TX uses a single shared buffer: at most one IN response may be outstanding.
  Naive pipelining (write,write,read,read) corrupts responses. Throughput is
  gained by packing multiple accesses per packet instead: read32 is one
  packet, read32_samples packs 3 fresh ER1 samples per packet.

read32() semantics note: the packet returns the channel register value
captured BEFORE the new write, so the ER2 verify of the previous read32 is
deferred by one call (mismatch triggers recover + full reselect + retry).
select() keeps the immediate write+readback verify, packed in one packet.
"""
import datetime
import os
import sys
import time
from pathlib import Path

from dirtyjtag import CMD_XFER, IR_ER1, IR_ER2, SIG_TDI, SIG_TMS

CMD_CLK = 0x06  # DirtyJTAG firmware cmd.h; not exposed by dirtyjtag.py

DEFAULT_JTAG_KHZ = int(os.environ.get("DIRTYJTAG_KHZ", "6000"))


def _dirtyjtag_dir():
    local = Path(__file__).resolve().parent
    if (local / "dirtyjtag.py").exists():
        return local
    env = os.environ.get("DIRTYJTAG_PATH")
    if env:
        path = Path(env).expanduser()
        return path.parent if path.suffix == ".py" else path
    return Path(__file__).resolve().parent.parent / "looptest"


sys.path.insert(0, str(_dirtyjtag_dir()))
from dirtyjtag import Ecp5Jtag  # noqa: E402

try:
    from dirtyjtag import reset_device  # noqa: E402
except ImportError:  # older dirtyjtag.py
    def reset_device():
        return None


def now():
    return datetime.datetime.now().strftime("%H:%M:%S")


# ---- DirtyJTAG2 fast access (single-packet transactions) --------------------
# All builders assume the TAP starts in Run-Test/Idle and leave it there.
# Navigation is merged with CMD_CLK multi-pulses (e.g. Exit1-DR -1-> Update-DR
# -1-> Select-DR in one clk(tms=1, pulses=2)), which skips Run-Test/Idle
# between accesses inside a packet. JUPDATE pulses on the way through
# Update-DR are harmless: ER1 reads shift in zeros, so er2_in[7] never
# re-commits a different channel.

_USE_FAST = None  # None = not probed yet; True/False after open_jtag probe


def _clk(tms=0, tdi=0, pulses=1, readout=False):
    sig = (SIG_TMS if tms else 0) | (SIG_TDI if tdi else 0)
    return [CMD_CLK | (0x80 if readout else 0), sig, pulses]


def _xfer_pkt(bits_tdi):
    """CMD_XFER payload; bits_tdi[0] is shifted first (LSB-first JTAG order)."""
    n = len(bits_tdi)
    payload = bytearray((n + 7) // 8)
    for i, b in enumerate(bits_tdi):
        if b:
            payload[i // 8] |= 0x80 >> (i % 8)
    return [CMD_XFER, n] + list(payload)


def _unpack_bits(rx, nbits):
    value = 0
    for i in range(nbits):
        if (rx[i // 8] >> (7 - (i % 8))) & 1:
            value |= 1 << i
    return value


def _ir_load(pkt, ir):
    """RTI -> ... -> Shift-IR, shift 7 bits; ends in Exit1-IR (8th bit pending)."""
    pkt += _clk(tms=1, pulses=2)              # RTI -> Select-DR -> Select-IR
    pkt += _clk(tms=0, pulses=2)              # -> Capture-IR -> Shift-IR
    pkt += _xfer_pkt([(ir >> i) & 1 for i in range(7)])
    pkt += _clk(tms=1, tdi=(ir >> 7) & 1)     # 8th IR bit + Exit1-IR


def _nav_shift_dr(pkt):
    """Exit1-IR -> Update-IR -> Select-DR -> Capture-DR -> Shift-DR."""
    pkt += _clk(tms=1, pulses=2)
    pkt += _clk(tms=0, pulses=2)


def _dr_shift(pkt, nbits, tdi_value=0, readout=True):
    """Shift nbits in Shift-DR; ends in Exit1-DR. Returns response byte count."""
    tdi_bits = [(tdi_value >> i) & 1 for i in range(nbits)]
    if nbits > 1:
        pkt += _xfer_pkt(tdi_bits[:nbits - 1])
    pkt += _clk(tms=1, tdi=tdi_bits[nbits - 1], readout=readout)
    return (nbits - 1 + 7) // 8 + (1 if readout else 0)


def _dr_exit(pkt):
    """Exit1-DR -> Update-DR -> Run-Test/Idle."""
    pkt += _clk(tms=1, pulses=1)
    pkt += _clk(tms=0, pulses=1)


def _access_fast(j, ir, nbits, tdi_value=0):
    """Generic single-packet IR-load + DR access; returns the DR value."""
    pkt = []
    _ir_load(pkt, ir)
    _nav_shift_dr(pkt)
    resp_dr = _dr_shift(pkt, nbits, tdi_value)
    _dr_exit(pkt)
    pkt += [0x00]                             # CMD_STOP
    j.write(pkt)
    rx = j.read(1 + resp_dr)                  # [IR tdo 1B][DR tdo...][last bit]
    value = _unpack_bits(rx[1:1 + (nbits - 1 + 7) // 8], nbits - 1)
    if resp_dr and rx[-1]:
        value |= 1 << (nbits - 1)
    return value


def _pkt_select_read(j, channel):
    """One packet (58B): IR=ER2 write `channel`, IR=ER1 read 32 bits.

    Returns (prev_channel, value) where prev_channel is the ER2 register
    content captured BEFORE this write (used by read32 for deferred verify).
    """
    pkt = []
    _ir_load(pkt, IR_ER2)
    _nav_shift_dr(pkt)
    _dr_shift(pkt, 8, 0x80 | channel, readout=True)     # A: ends Exit1-DR
    pkt += _clk(tms=1, pulses=3)              # UpdDR -> SelDR -> SelIR (no RTI)
    pkt += _clk(tms=0, pulses=2)              # -> Capture-IR -> Shift-IR
    pkt += _xfer_pkt([(IR_ER1 >> i) & 1 for i in range(7)])
    pkt += _clk(tms=1, tdi=(IR_ER1 >> 7) & 1)
    _nav_shift_dr(pkt)
    resp_c = _dr_shift(pkt, 32, 0)                      # C: read, ends Exit1-DR
    _dr_exit(pkt)
    pkt += [0x00]
    j.write(pkt)
    # response: [A: IR 1B][A: DR 1B][A: last 1B][C: IR 1B][C: DR 4B][C: last 1B]
    rx = j.read(9)
    prev = _unpack_bits(rx[1:2], 7) | ((1 if rx[2] else 0) << 7)
    value = _unpack_bits(rx[4:8], 31) | ((1 if rx[8] else 0) << 31)
    return prev, value


def _pkt_select_verify(j, channel):
    """One packet (42B): IR=ER2 write, then enable=0 readback in the same
    packet. Returns the post-write channel register value."""
    pkt = []
    _ir_load(pkt, IR_ER2)
    _nav_shift_dr(pkt)
    _dr_shift(pkt, 8, 0x80 | channel, readout=False)    # A: write
    pkt += _clk(tms=1, pulses=2)              # UpdDR -> SelDR (no RTI)
    pkt += _clk(tms=0, pulses=2)              # -> Capture-DR -> Shift-DR
    resp_b = _dr_shift(pkt, 8, 0, readout=True)         # B: readback
    _dr_exit(pkt)
    pkt += [0x00]
    j.write(pkt)
    # response: [A: IR 1B][A: DR 1B][B: DR 1B][B: last 1B]
    rx = j.read(4)
    return _unpack_bits(rx[2:3], 7) | ((1 if rx[3] else 0) << 7)


MAX_SAMPLES_PER_PKT = 3  # 6 + 15*n + CMD_STOP <= 64B


def _pkt_er1_reads(j, n):
    """One packet with n (<=3) fresh ER1 samples of the current channel.
    IR must already be ER1 (e.g. right after _pkt_select_read). Returns
    a list of n values."""
    assert 1 <= n <= MAX_SAMPLES_PER_PKT
    pkt = []
    pkt += _clk(tms=1, pulses=1) + _clk(tms=0, pulses=2)  # RTI -> Shift-DR
    sizes = []
    for i in range(n):
        sizes.append(_dr_shift(pkt, 32, 0, readout=True))  # 5B response each
        if i < n - 1:
            pkt += _clk(tms=1, pulses=2)        # UpdDR -> SelDR (no RTI)
            pkt += _clk(tms=0, pulses=2)        # -> Capture-DR -> Shift-DR
    _dr_exit(pkt)
    pkt += [0x00]
    j.write(pkt)
    rx = j.read(sum(sizes))
    values = []
    off = 0
    for s in sizes:
        dr_bytes = s - 1
        v = _unpack_bits(rx[off:off + dr_bytes], 31)
        if rx[off + dr_bytes]:
            v |= 1 << 31
        values.append(v)
        off += s
    return values


def _probe_fast(e):
    """One-time capability check: fast IDCODE must match the legacy read."""
    global _USE_FAST
    if _USE_FAST is not None:
        return
    try:
        legacy = e.jtag.read_reg(0xE0, 32)  # IR_IDCODE
        _USE_FAST = _access_fast(e.jtag, 0xE0, 32) == legacy
    except Exception:
        _USE_FAST = False
    print("fast path", "enabled" if _USE_FAST else "disabled, legacy fallback",
          flush=True)


def _access(e, ir, nbits, tdi_value=0):
    """Fast IR+DR access with automatic legacy fallback."""
    if _USE_FAST:
        return _access_fast(e.jtag, ir, nbits, tdi_value)
    if tdi_value:
        return e.jtag.write_reg(ir, nbits, tdi_value)
    return e.jtag.read_reg(ir, nbits)


def open_jtag(khz=None):
    e = Ecp5Jtag(khz=DEFAULT_JTAG_KHZ if khz is None else khz)
    print("idcode", hex(e.idcode()), flush=True)
    _probe_fast(e)
    return e


def recover(e):
    """Try TAP reset, then full USB reset/reopen if the target is wedged."""
    try:
        e.jtag.tap_reset()
    except Exception:
        try:
            e.close()
        except Exception:
            pass
        try:
            reset_device()
        except Exception:
            pass
        time.sleep(0.2)
        e = Ecp5Jtag(khz=DEFAULT_JTAG_KHZ)
    # TAP reset clears the FPGA-side channel register and turns auto-rotate
    # scan off (jrstn resets the scan controller)
    e._fast_sel = 0
    e._burst_ir = False
    e._burst_autoscan = False
    return e


def select(e, channel):
    """Select an ER2 channel, verifying readback; returns (ok, jtag).

    Fast: one packet carrying the write and an enable=0 readback access
    (immediate verify, same capture semantics as legacy select_channel).
    """
    for _ in range(6):
        try:
            if _USE_FAST:
                rb = _pkt_select_verify(e.jtag, channel)
                if (rb & 0x7F) == channel:
                    e._fast_sel = channel
                    return True, e
            elif e.select_channel(channel) == channel:
                return True, e
        except Exception:
            pass
        e = recover(e)
    return False, e


def write_er2(e, value, verify=True):
    """Raw ER2 write of `value` (7 bits; bit7 enable set internally).

    Used for reserved-index control writes (ILA trigger source 0x70..0x77,
    PEQ coefficient loader 0x6C..0x6F).  The write also lands in the channel
    register (readback clamps to ch0), so the caller must select() a real
    channel before its next ER1 read.  Keeps the deferred-verify bookkeeping
    consistent with read32().  Returns (ok, jtag).

    verify=False: fire the write once without the readback comparison.  This
    is REQUIRED for count-framed data streams (e.g. coefficient images): a
    data chunk equal to a command code (0x7F auto-rotate, ...) makes the
    debug's channel readback differ from the payload by design, and the
    default retry would RE-SEND the chunk -- shifting garbage into the
    stream (count-based framing turns every commit into a data write).
    """
    value &= 0x7F
    attempts = 6 if verify else 1
    for _ in range(attempts):
        try:
            rb = _pkt_select_verify(e.jtag, value)
            e._fast_sel = value
            # stash the post-write readback: with verify=False the caller
            # (count-framed streams) checks it itself and restarts the whole
            # stream on mismatch -- a retry here would shift the chunk twice
            e._last_er2_rb = rb & 0x7F
            if verify and (rb & 0x7F) != value:
                raise RuntimeError("ER2 write verify: got %02X" % (rb & 0x7F,))
            return True, e
        except Exception:
            if not verify:
                e = recover(e)
                return False, e         # transport error: caller restarts
            pass
        e = recover(e)
    return False, e


def read32(e, channel):
    """Select `channel` and read its ER1 word; returns (value|None, jtag).

    Fast: a single packet does the ER2 write and the ER1 read. The ER2
    readback of the PREVIOUS call's write is checked here (deferred verify);
    a mismatch triggers recover + full reselect + retry.
    """
    if not _USE_FAST:
        ok, e = select(e, channel)
        if not ok:
            return None, e
        try:
            return _access(e, IR_ER1, 32, 0), e
        except Exception:
            return None, e
    for _ in range(6):
        try:
            expect = getattr(e, "_fast_sel", None)
            prev, value = _pkt_select_read(e.jtag, channel)
            if expect is not None and (prev & 0x7F) != (expect & 0x7F):
                raise RuntimeError(
                    "ER2 channel drifted: expected %d, read %d"
                    % (expect & 0x7F, prev & 0x7F))
            e._fast_sel = channel
            return value, e
        except Exception:
            pass
        e = recover(e)
    return None, e


def read32_samples(e, channel, n):
    """Select `channel` and take n fresh ER1 samples; returns (list, jtag).

    Fast: the first sample comes from the select+read packet, the rest are
    packed MAX_SAMPLES_PER_PKT per packet (one USB round trip each).
    Failed samples are returned as None (never partial/garbage).
    """
    samples = []
    value, e = read32(e, channel)
    samples.append(value)
    if value is None:
        return samples, e
    if not _USE_FAST:
        while len(samples) < n:
            value, e = read32(e, channel)
            samples.append(value)
            if value is None:
                break
        return samples, e
    try:
        while len(samples) < n:
            k = min(n - len(samples), MAX_SAMPLES_PER_PKT)
            samples += _pkt_er1_reads(e.jtag, k)
    except Exception:
        samples.append(None)
    return samples, e


def read_channel(e, channel, decoder):
    """Select `channel`, read, and decode; returns (decoded|None, jtag)."""
    value, e = read32(e, channel)
    return (decoder(value) if value is not None else None), e


# ---- auto-rotate burst scan (ecp5_jtagg_debug auto-rotate) -----------------
# ER2 write 0x7F enables the fabric scan: the channel register restarts at 0
# and advances by one at every ER1 read's Update-DR. Each word still carries
# its unique tag, so callers identify channels without positional alignment.

AUTOSCAN_CHANNEL = 127   # ER2 index that enables the scan (0x7F)


def enable_autoscan(e):
    """Enable fabric auto-rotate scan; returns (ok, jtag).

    Deliberately does NOT use select(): the RTL restarts the channel
    register at 0 on the enable write, so the readback verify must expect
    0, not 127. Recover clears the mode (TAP reset -> jrstn -> scan off).
    """
    ok, e = False, e
    for _ in range(3):
        try:
            if _USE_FAST:
                rb = _pkt_select_verify(e.jtag, AUTOSCAN_CHANNEL)
            else:
                e.write_er2(AUTOSCAN_CHANNEL)
                rb = e.read_er2() & 0x7F
            if (rb & 0x7F) == 0:
                e._burst_autoscan = True
                e._burst_ir = False      # IR currently left at ER2
                return True, e
        except Exception:
            pass
        e = recover(e)
    return False, e


def read32_burst(e, n):
    """Take n ER1 reads under auto-rotate scan; returns (values, jtag).

    Values arrive in scan order (ch0, ch1, ... wrapping); each word carries
    its unique tag, so callers bucket by tag instead of position. Transport
    failures raise (the caller reconnects); enable_autoscan is re-issued
    automatically after any recover (TAP reset turns the scan off).
    """
    if not getattr(e, "_burst_autoscan", False):
        ok, e = enable_autoscan(e)
        if not ok:
            raise RuntimeError("enable_autoscan failed")
    values = []
    try:
        if not getattr(e, "_burst_ir", False):
            # IR load + the first scan read (ch0) in one packet
            values.append(_access(e, IR_ER1, 32, 0))
            e._burst_ir = True
        while len(values) < n:
            k = min(n - len(values), MAX_SAMPLES_PER_PKT)
            values += _pkt_er1_reads(e.jtag, k)
    except Exception:
        e._burst_ir = False
        raise
    return values, e


# ---- long ER1 scan (ILA burst readout) --------------------------------------
# One DR scan of nbits on ER1, chunked into <=248-bit CMD_XFERs. Used by
# ila_read.py to pull a whole capture window in a single scan.

def load_er1(e):
    """Load IR=ER1 and return to Run-Test/Idle, with no DR access between.

    Needed after select() (which leaves IR=ER2) when the next DR scan must
    be the first ER1 access, e.g. an ILA burst whose Capture-DR edge is
    part of the protocol.
    """
    if not _USE_FAST:
        return e
    pkt = []
    _ir_load(pkt, IR_ER1)
    pkt += _clk(tms=1, pulses=1)           # Exit1-IR -> Update-IR
    pkt += _clk(tms=0, pulses=1)           # -> Run-Test/Idle
    pkt += [0x00]                          # CMD_STOP
    e.jtag.write(pkt)
    e.jtag.read(1)
    return e


def long_er1_scan(e, nbits):
    """One ER1 DR scan of nbits; returns the shifted-out value as an int
    (bit i = i-th bit out). Assumes IR=ER1 loaded and TAP in
    Run-Test/Idle; leaves TAP in Run-Test/Idle. Falls back to the legacy
    read_reg path when fast access is unavailable (that path may not
    support very long scans).

    The scan is paced one CMD_XFER per USB round trip: the TAP simply
    holds in Shift-DR while the host waits (TCK stops, TMS stays 0), so
    round trips are protocol-invisible.  The previous single-fire
    implementation streamed the whole ~2 kB command burst back to back,
    which outran the probe firmware's USB OUT buffering and crashed it
    into the RP2040 bootloader -- reproducibly, three times, only on the
    long ILA burst (2026-12-16, 2026-12-19 x2); short reads and
    openFPGALoader's synchronously-paced transfers never trigger it.
    """
    if not _USE_FAST:
        return e.jtag.read_reg(IR_ER1, nbits)
    pkt = []
    pkt += _clk(tms=1, pulses=1)           # RTI -> Select-DR
    pkt += _clk(tms=0, pulses=2)           # -> Capture-DR -> Shift-DR
    pkt += [0x00]                          # CMD_STOP; TAP parked in Shift-DR
    e.jtag.write(pkt)
    # navigation-only batch -> no TDO response bytes (see _access_fast)

    value = 0
    consumed = 0                           # bits shifted out so far
    remaining = nbits - 1                  # last bit via CMD_CLK readout
    while remaining > 0:
        chunk = min(remaining, 248)
        pkt = _xfer_pkt([0] * chunk) + [0x00]
        e.jtag.write(pkt)
        want = (chunk + 7) // 8
        rx = e.jtag.read(want)
        if len(rx) < want:
            raise RuntimeError(
                "long_er1_scan: short response %d/%d bytes at bit %d "
                "(%d-bit scan); USB transport interrupted?"
                % (len(rx), want, consumed, nbits))
        value |= _unpack_bits(rx, chunk) << consumed
        consumed += chunk
        remaining -= chunk

    pkt = _clk(tms=1, readout=True)        # last bit + Exit1-DR
    _dr_exit(pkt)
    pkt += [0x00]                          # CMD_STOP
    e.jtag.write(pkt)
    rx = e.jtag.read(1)
    if not rx:
        raise RuntimeError("long_er1_scan: no response for last bit")
    if rx[-1]:
        value |= 1 << (nbits - 1)
    return value
