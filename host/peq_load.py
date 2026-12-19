#!/usr/bin/env python3
"""Load PEQ coefficients into the running FPGA over JTAG (P5.2).

Protocol (rtl/peq_coef_load.v): ER2 writes on the reserved indices
  0x6E start a load, then 69 raw 7-bit data chunks (count-based framing:
  every value is data except 0x6E, which restarts the framing -- the
  whole-image retry relies on this, and images containing a 0x6E chunk
  are rejected up front), 0x6F commit (filter state kept),
  0x6D commit + state clear.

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
import json
import re
import sys
import time
from pathlib import Path

from jtag_common import open_jtag, write_er2

PEQ_RTL = "rtl/peq_stereo.v"
COEF_RE = re.compile(r"\b(B0|B1|B2|A1|A2)(_48)?\b\s*=\s*24'sh([0-9A-Fa-f]{6})")
SEL_NAMES = ("B0", "B1", "B2", "A1", "A2")
N_BANKS, N_BANDS, N_SEL = 2, 2, 5
N_BITS = N_BANKS * N_BANDS * N_SEL * 24
N_CHUNKS = (N_BITS + 6) // 7            # 69

IDX_UNLOCK, IDX_START, IDX_ABORT, IDX_COMMIT, IDX_COMMIT_CLR = 0x6B, 0x6E, 0x6C, 0x6F, 0x6D
# chunks whose value is one of these: the DEBUG decodes them as commands, so
# their ER2 readback differs from the payload by design (0x7F = auto-rotate
# => channel reads 0) -- skip the readback check for them.  (0x6B/0x6C as
# DATA chunks are consumed as data by the loader; only the readback skip
# applies here.  0x6E as a data chunk is impossible: pack() + the pre-flight
# below reject such images, because 0x6E restarts the loader framing.)
COMMAND_CODES = {IDX_UNLOCK, IDX_START, IDX_ABORT, IDX_COMMIT, IDX_COMMIT_CLR, 0x7F}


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


def img_to_json(img):
    """img dict -> readable nested JSON structure.

    {"bank0": {"band0": {"B0": -40944, ...}, "band1": {...}}, "bank1": {...}}
    Coefficients are signed 24-bit integers (JSON handles negatives).
    """
    out = {}
    for bank in (0, 1):
        bk = f"bank{bank}"
        out[bk] = {}
        for band in (0, 1):
            bd = f"band{band}"
            out[bk][bd] = {name: img[(bank, band, name)] for name in SEL_NAMES}
    return out


def json_to_img(data, base):
    """JSON structure -> img dict on top of `base` (missing keys fall back)."""
    img = dict(base)
    for bk, bands in (data or {}).items():
        bank = int(bk.replace("bank", ""))
        if not (0 <= bank < N_BANKS):
            raise ValueError(f"preset bank out of range: {bk}")
        for bd, coefs in (bands or {}).items():
            band = int(bd.replace("band", ""))
            if not (0 <= band < N_BANDS):
                raise ValueError(f"preset band out of range: {bd}")
            for name, val in (coefs or {}).items():
                if name not in SEL_NAMES:
                    raise ValueError(f"preset coefficient name: {name}")
                val = int(val)
                if not (-(1 << 23) <= val < (1 << 23)):
                    raise ValueError(f"coefficient out of signed 24-bit range: {bk}/{bd}/{name}={val}")
                img[(bank, band, name)] = val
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
    if m.group(4).lstrip('-').lower().startswith('0x') and 0x800000 <= val < 0x1000000:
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
        # RTL slice [sel*24 +: 24] as a signed value: bit (base+k) = coeff bit k
        for b in range(24):
            if (val >> b) & 1:
                v |= 1 << (g * 120 + sel * 24 + b)
    return v


def selfcheck():
    """Non-circular regression for pack() and the chunk framing.

    The board debugging session (2026-12-19) found two independent bugs the
    original tests missed: the host's per-coefficient bit order was reversed
    (self-oscillation on the board) and the loader double-shifted on the
    JUPDATE level.  These goldens are HAND-DERIVED from the RTL layout, not
    from pack() itself, so a future "fix" that flips an order fails here.
    """
    img = rtl_image()
    img[(0, 0, 'B0')] = 0x005432        # the compiled B0 (already the value)
    img[(1, 1, 'A2')] = 0x400001        # distinctive asymmetric pattern
    v = pack(img)

    # golden 1: group 0 (bank0/band0) B0 slice == B0, LSB at group bit 0
    g0_b0 = (v >> (0 * 120)) & 0xFFFFFF
    assert g0_b0 == 0x005432, f"group0 B0 slice {g0_b0:#08x} != 0x005432"

    # golden 2: group 0's B1 slice (sel 1) == the compiled B1 (0xFF6010 -> -40944)
    g0_b1 = (v >> (1 * 24)) & 0xFFFFFF
    assert g0_b1 == 0xFF6010, f"group0 B1 slice {g0_b1:#08x} != 0xFF6010"

    # golden 3: group 3 (bank1/band1) A2 slice (sel 4) == 0x400001
    g3_a2 = (v >> (3 * 120 + 4 * 24)) & 0xFFFFFF
    assert g3_a2 == 0x400001, f"group3 A2 slice {g3_a2:#08x} != 0x400001"

    # golden 4: the bypass band (bank0/band1) B0 == 1.0 (0x008000)
    g1_b0 = (v >> (1 * 120)) & 0xFFFFFF
    assert g1_b0 == 0x008000, f"group1 B0 slice {g1_b0:#08x} != 0x008000"

    # golden 5: the chunk stream round-trips through the RTL shift model
    # (loader: sr <= {sr[N-8:0], wdata[6:0]}, 69 x 7-bit, MSB chunk first)
    # chunk 0 carries the 3 implicit pad bits in its high bits (69 x 7 = 483
    # slots for 480 bits); the pad must be at the stream HEAD: a tail pad
    # shifts the whole image up 3 bits (every coefficient x8 ->
    # self-oscillation, found on board)
    chunks = [(v >> (7 * (N_CHUNKS - 1 - k))) & 0x7F for k in range(N_CHUNKS)]
    sr = 0
    for c in chunks:
        sr = ((sr << 7) | c) & ((1 << N_BITS) - 1)
    assert sr == v, "chunk stream does not rebuild the image"

    # golden 6: hand-derived chunk from the compiled B0 = 0x005432
    # (group 0 at V[23:0]): B0 bits[13:7] = 0b0101000 -> chunk 67
    assert chunks[67] == 0x28, f"chunk 67 {chunks[67]:#04x} != 0x28"
    assert chunks[68] == 0x32, f"chunk 68 {chunks[68]:#04x} != 0x32"
    # golden 7: JSON round-trip preserves every coefficient, including
    # negatives (the sign handling was a live bug class)
    img_json = dict(img)
    img_json[(0, 0, 'B1')] = -40944
    img_json[(1, 1, 'A2')] = -1
    rt = json_to_img(json.loads(json.dumps(img_to_json(img_json))), img_json)
    assert rt == img_json, "JSON round-trip lost coefficients"
    assert rt[(0, 0, 'B1')] == -40944 and rt[(1, 1, 'A2')] == -1

    print("selfcheck OK: packing, slice layout, chunk framing and JSON "
          "round-trip all match the hand-derived goldens")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selfcheck", action="store_true",
                    help="run the packing/framing goldens and exit")
    ap.add_argument("--show", action="store_true",
                    help="print the coefficient image that would be committed")
    ap.add_argument("--save FILE", dest="save", metavar="FILE",
                    help="write the coefficient image to FILE (JSON), then commit")
    ap.add_argument("--load FILE", dest="load", metavar="FILE",
                    help="use FILE's coefficients as the base image, then commit")
    ap.add_argument("--set", action="append", default=[],
                    help="override BANK,BAND,SEL=VALUE (repeatable)")
    ap.add_argument("--clear-state", action="store_true",
                    help="commit with a filter state clear (0x6D instead of 0x6F)")
    args = ap.parse_args()
    if args.selfcheck:
        return selfcheck()

    img = rtl_image()
    if args.load:
        data = json.loads(Path(args.load).read_text())
        img = json_to_img(data, img)
        print("base image from %s" % args.load)
    for spec in args.set:
        key, val = parse_override(spec, img)
        print("override %s = %d (0x%06X)" % (key, val, val & 0xFFFFFF))
    if args.show:
        print(json.dumps(img_to_json(img), indent=2))

    if args.save:
        Path(args.save).write_text(json.dumps(img_to_json(img), indent=2) + "\n")
        print("saved image to %s" % args.save)

    v = pack(img)

    # pre-flight: 0x6E is the only value the loader framing cannot carry as
    # data (it restarts the framing).  0x6B/0x6C are consumed as data; only
    # 0x6E would silently mis-frame the image, so reject it loudly here.
    chunks = [(v >> (7 * (N_CHUNKS - 1 - k))) & 0x7F for k in range(N_CHUNKS)]
    if IDX_START in chunks:
        print("ERROR: image contains a 0x6E (START) chunk at index %d -- "
              "count-based framing cannot carry it; adjust the coefficients"
              % chunks.index(IDX_START), file=sys.stderr)
        return 1

    e = open_jtag()

    # whole-image retries: a USB hiccup mid-stream loses a chunk silently
    # (verify=False, count framing), and a partial image = garbage
    # coefficients (possibly self-oscillating).  Restarting the framing
    # with 0x6E is idempotent, so just redo the whole image.
    for attempt in range(3):
        ok, e = write_er2(e, IDX_UNLOCK)         # unlock (0x6B)
        if not ok:
            print("ERROR: unlock write failed", file=sys.stderr)
            return 1
        ok, e = write_er2(e, IDX_START)
        if not ok:
            print("ERROR: start write failed", file=sys.stderr)
            return 1
        failed = None
        for k in range(N_CHUNKS):
            # chunk 0 carries the 3 implicit pad bits in its high bits
            # (69 x 7 = 483 slots for 480 bits); the pad must be at the
            # stream HEAD: a tail pad would shift the whole image up 3 bits
            # (every coefficient x8 -> self-oscillation, found on board)
            chunk = chunks[k]
            # single-attempt write; the readback (an ER2 read does NOT
            # commit, so it is safe inside load mode) verifies the byte
            ok, e = write_er2(e, chunk, verify=False)
            if not ok:
                failed = k
                break
            if chunk not in COMMAND_CODES and e._last_er2_rb != chunk:
                print("note: chunk %d readback %02X != %02X"
                      % (k, e._last_er2_rb, chunk), file=sys.stderr)
                failed = k
                break
        if failed is None:
            break
        print("WARNING: data chunk %d failed (attempt %d); restarting image"
              % (failed, attempt + 1), file=sys.stderr)
        time.sleep(0.05)
    else:
        print("ERROR: image load failed after 3 attempts", file=sys.stderr)
        return 1
    commit = IDX_COMMIT_CLR if args.clear_state else IDX_COMMIT
    ok, e = write_er2(e, commit)
    if not ok:
        print("ERROR: commit write failed", file=sys.stderr)
        return 1
    print("committed %d chunks (%d bits), state %s"
          % (N_CHUNKS, N_BITS, "CLEARED" if args.clear_state else "kept"))
    time.sleep(0.01)                               # CDC copy window
    # state file: the last committed image, for peq_response.py --coeffs
    # (semantics: "the last runtime commit"; a flash/refresh resets the FPGA
    # to the compiled defaults, and the next peq_load commit rewrites this)
    state = Path("out/peq_state.json")
    state.parent.mkdir(exist_ok=True)
    state.write_text(json.dumps(img_to_json(img), indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
