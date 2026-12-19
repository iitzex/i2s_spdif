#!/usr/bin/env python3
"""Load PEQ coefficients into the running FPGA over JTAG (P5.2).

Protocol (rtl/peq_coef_load.v): ER2 writes on the reserved indices
  0x6E start a load, then 69 raw 7-bit data chunks (count-based framing),
  0x6F commit (filter state kept), 0x6D commit + state clear,
  0x6C abort a partial load.

The coefficient image is 480 bits: group g = bank*2 + band occupies bits
[g*120 +: 120], and within a group the five 24-bit coefficients sit
LSB-first as B0, B1, B2, A1, A2 -- matching the packed constant in
rtl/peq_stereo.v.

By default the image starts from the coefficients compiled into the RTL
(parsed exactly like peq_response.py), so a single --set overrides one
coefficient and everything else stays as-built.

Examples:
  # halve the band-0 numerator (whole response drops ~2.3 dB), clear state
  python3 peq_load.py --set 0,0,B0=0x0040A0 --clear-state
  # restore whatever the RTL was built with
  python3 peq_load.py
  # verify with: python3 peq_response.py --sweeps 3
"""
import argparse
import re
import sys
import time
from pathlib import Path

from jtag_common import write_er2

PEQ_RTL = "rtl/peq_stereo.v"
COEF_RE = re.compile(r"\b(B0|B1|B2|A1|A2)(_48)?\b\s*=\s*24'sh([0-9A-Fa-f]{6})")
SEL_NAMES = ("B0", "B1", "B2", "A1", "A2")
N_BANKS, N_BANDS, N_SEL = 2, 2, 5
N_BITS = N_BANKS * N_BANDS * N_SEL * 24
N_CHUNKS = (N_BITS + 6) // 7            # 69

IDX_START, IDX_ABORT, IDX_COMMIT, IDX_COMMIT_CLR = 0x6E, 0x6C, 0x6F, 0x6D


def rtl_image(path=PEQ_RTL):
    """Build the 480-bit default image from the RTL constants.

    Returns dict[(bank, band, sel_name)] = signed 24-bit value, with
    band 0 = the parsed EQ banks and band 1 = transparent bypass.
    """
    text = Path(path).read_text()
    raw = {0: {}, 1: {}}
    for name, suffix, hexval in COEF_RE.findall(text):
        val = int(hexval, 16)
        if val & 0x800000:
            val -= 1 << 24
        raw[1 if suffix else 0][name] = val
    img = {}
    for bank in (0, 1):
        for band in (0, 1):
            for sel, name in enumerate(SEL_NAMES):
                if band == 0:
                    img[(bank, band, name)] = raw[bank][name]
                else:                       # bypass band
                    img[(bank, band, name)] = 0x008000 if name == "B0" else 0
    return img


def parse_override(spec, img):
    """--set BANK,BAND,SEL=VALUE (SEL by name, VALUE decimal or 0x-hex)."""
    m = re.fullmatch(r"(\d),(\d),(B0|B1|B2|A1|A2)=(-?(?:0[xX][0-9A-Fa-f]+|\d+))",
                     spec.strip())
    if not m:
        raise ValueError(f"bad --set '{spec}' (want BANK,BAND,SEL=VALUE)")
    bank, band, name = int(m.group(1)), int(m.group(2)), m.group(3)
    val = int(m.group(4), 0)
    # hex input is the raw 24-bit pattern: interpret bit23 as sign
    if not m.group(4).lstrip('-').lower().startswith('0x'):
        pass                               # decimal: already signed
    elif 0x800000 <= val < 0x1000000:
        val -= 1 << 24                     # two's complement 24-bit
    if not (0 <= bank < N_BANKS and 0 <= band < N_BANDS):
        raise ValueError(f"bank/band out of range in '{spec}'")
    if not (-(1 << 23) <= val < (1 << 23)):
        raise ValueError(f"coefficient out of signed 24-bit range in '{spec}'")
    img[(bank, band, name)] = val
    return (bank, band, name), val


def pack(img):
    """dict -> 480-bit integer (RTL bit order, see module docstring)."""
    v = 0
    for (bank, band, name), val in img.items():
        g = bank * N_BANDS + band
        sel = SEL_NAMES.index(name)
        for b in range(24):
            if (val >> (23 - b)) & 1:
                v |= 1 << (g * 120 + sel * 24 + b)
    return v


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--set", action="append", default=[],
                    help="override BANK,BAND,SEL=VALUE (repeatable)")
    ap.add_argument("--clear-state", action="store_true",
                    help="commit with a filter state clear (0x6D instead of 0x6F)")
    args = ap.parse_args()

    img = rtl_image()
    for spec in args.set:
        key, val = parse_override(spec, img)
        print("override %s = %d (0x%06X)" % (key, val, val & 0xFFFFFF))

    v = pack(img)
    from jtag_common import open_jtag
    e = open_jtag()

    ok, e = write_er2(e, IDX_START)
    if not ok:
        print("ERROR: ER2 start write failed", file=sys.stderr)
        return 1
    padded = v << (N_CHUNKS * 7 - N_BITS)          # 3 leading zero bits
    for k in range(N_CHUNKS):
        chunk = (padded >> (7 * (N_CHUNKS - 1 - k))) & 0x7F
        # verify=False: a data chunk may equal a command code (0x7F ...),
        # whose readback differs by design -- and a retry would shift the
        # chunk twice (count-based framing makes every commit a data write)
        ok, e = write_er2(e, chunk, verify=False)
        if not ok:
            print("ERROR: data chunk %d failed" % k, file=sys.stderr)
            return 1
    commit = IDX_COMMIT_CLR if args.clear_state else IDX_COMMIT
    ok, e = write_er2(e, commit)
    if not ok:
        print("ERROR: commit write failed", file=sys.stderr)
        return 1
    print("committed %d chunks (%d bits), state %s"
          % (N_CHUNKS, N_BITS, "CLEARED" if args.clear_state else "kept"))
    time.sleep(0.01)                               # CDC copy window
    return 0


if __name__ == "__main__":
    sys.exit(main())
