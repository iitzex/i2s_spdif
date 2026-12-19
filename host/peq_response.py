#!/usr/bin/env python3
"""Measure the board's real PEQ frequency response (MEASURE bitstream).

Requires `make build MEASURE=1 && make flash` (or SRAM load): the FPGA then
replaces the I2S stream at the PEQ input with an auto-sweeping test tone
(64 log-spaced frequencies, 100 Hz .. 12 kHz) and publishes the per-frequency
output peak on JTAG ch13.

For each frequency the script computes the expected DDS input sampled peak
offline (same phase accumulator + LUT as the RTL) so that
    |H| = measured_out_peak / expected_in_peak
recovers the true response despite per-frequency sample-grid undershoot.

Usage: python3 peq_response.py [--sweeps 3 | --selfcheck]
"""
import argparse
import cmath
import json
import math
import re
import sys
import time
from pathlib import Path

from jtag_common import open_jtag, read32
from jtag_channels import decode

CLK25_HZ = 25_000_000
PEQ_RTL = "rtl/peq_stereo.v"
COEF_NAMES = ("B0", "B1", "B2", "A1", "A2")
COEF_RE = re.compile(r"\b(B0|B1|B2|A1|A2)(_48)?\b\s*=\s*24'sh([0-9A-Fa-f]{6})")

FS = {0: 44100.0, 1: 48000.0}
BYPASS = (0x008000, 0, 0, 0, 0)          # b0=1.0, rest 0 (transparent band)
STATE_FILE = "out/peq_state.json"
FREQS = [100.0 * (12000.0 / 100.0) ** (i / 63) for i in range(64)]
STEP_SAMPLES = 1024
SETTLE_SAMPLES = 256
LUT_N = 1024
AMP_SHIFT = 6


def rtl_coeffs(path=PEQ_RTL):
    """Parsed compiled coefficients: {bank: {band: (B0,B1,B2,A1,A2)}}.

    Band 0 = the compiled EQ banks; band 1 = transparent bypass (the
    runtime bands are transparent until loaded).
    """
    text = Path(path).read_text()
    raw = {0: {}, 1: {}}
    for name, suffix, hexval in COEF_RE.findall(text):
        bank = 1 if suffix else 0
        val = int(hexval, 16)
        if val & 0x800000:          # 24-bit two's complement -> signed int
            val -= 1 << 24
        raw[bank][name] = val
    return {bank: {0: tuple(raw[bank][n] for n in COEF_NAMES), 1: BYPASS}
            for bank in (0, 1)}


def json_to_coeffs(data, base):
    """preset JSON (peq_load.py format) -> coeffs on top of `base`."""
    out = {b: dict(bands) for b, bands in base.items()}
    for bk, bands in (data or {}).items():
        bank = int(str(bk).replace("bank", ""))
        if bank not in out:
            raise ValueError(f"preset bank out of range: {bk}")
        for bd, coefs in (bands or {}).items():
            band = int(str(bd).replace("band", ""))
            if band not in out[bank]:
                raise ValueError(f"preset band out of range: {bd}")
            vals = []
            for i, n in enumerate(COEF_NAMES):
                if n in (coefs or {}):
                    v = int(coefs[n])
                    if not (-(1 << 23) <= v < (1 << 23)):
                        raise ValueError(f"{bk}/{bd}/{n}={v}: signed 24-bit overflow")
                    vals.append(v)
                else:
                    vals.append(out[bank][band][i])
            out[bank][band] = tuple(vals)
    return out


def load_coeffs(coeffs_file):
    """Coefficient source, three tiers:
    --coeffs FILE  >  out/peq_state.json (the last runtime commit)  >  RTL.
    Returns (coeffs, source_description).
    """
    if coeffs_file:
        data = json.loads(Path(coeffs_file).read_text())
        return json_to_coeffs(data, rtl_coeffs()), f"preset {coeffs_file}"
    state = Path(STATE_FILE)
    if state.exists():
        try:
            data = json.loads(state.read_text())
            return json_to_coeffs(data, rtl_coeffs()), f"state {STATE_FILE}"
        except (ValueError, json.JSONDecodeError) as exc:
            print(f"WARNING: {state} unreadable ({exc}); using RTL constants",
                  file=sys.stderr)
    return rtl_coeffs(), f"RTL constants ({PEQ_RTL})"


def dds_lut():
    """The DDS sine LUT, sign-extended to signed 16-bit (matches RTL `reg signed [15:0]`)."""
    with open("rtl/dds_lut_1024x16.hex") as f:
        raw = [int(x, 16) for x in f.read().split()]
    return [x - 0x10000 if x >= 0x8000 else x for x in raw]


def dds_in_peak(f_idx, bank, lut):
    """Peak of the DDS sample sequence over the peak window (post-settle),
    computed exactly like the RTL (phase accumulator + LUT)."""
    Fs = FS[bank]
    word = round(FREQS[f_idx] * (1 << 32) / Fs)
    phase = 0
    peak = 0
    for n in range(STEP_SAMPLES):
        if n >= SETTLE_SAMPLES:
            s = lut[(phase >> 22) & 0x3FF] << AMP_SHIFT
            peak = max(peak, abs(s))
        phase = (phase + word) & 0xFFFFFFFF
    return peak


def design_db(f_idx, bank, coeffs):
    """Cascade of all bands at f_idx (dB); each band uses its quantized
    Q8.15 coefficients (bit-exact with the hardware)."""
    w = 2 * math.pi * FREQS[f_idx] / FS[bank]
    e1 = cmath.exp(-1j * w)
    e2 = cmath.exp(-2j * w)
    h = 1.0
    for (b0, b1, b2, a1, a2) in coeffs[bank].values():
        b0, b1, b2, a1, a2 = (x / 32768 for x in (b0, b1, b2, a1, a2))
        h *= (b0 + b1 * e1 + b2 * e2) / (1 + a1 * e1 + a2 * e2)
    mag = abs(h)
    return 20 * math.log10(mag) if mag else float('-inf')


def selfcheck():
    """Non-circular goldens for the host-side measurement model.

    LUT goldens come from the RTL contract (`reg signed [15:0]` LUT, `<<< 6`):
    reading the hex as unsigned doubles the input peak and produces the
    constant -6 dB error seen on 2026-12-19.  Cascade goldens are the board
    sweep results at the log-spaced point nearest 1 kHz (977.4 Hz), so they
    are external evidence, not values recomputed by `design_db()`.
    """
    lut = dds_lut()
    assert len(lut) == LUT_N, f"LUT length {len(lut)} != {LUT_N}"
    assert min(lut) == -32767, f"LUT min {min(lut)} != -32767 (signed 16-bit)"
    assert max(lut) == 32767, f"LUT max {max(lut)} != 32767 (signed 16-bit)"
    assert dds_in_peak(0, 0, lut) == 2097088, (
        f"dds_in_peak(100 Hz) = {dds_in_peak(0, 0, lut)}, expected 2097088 "
        "(32767 << 6); unsigned LUT would give 4181440")

    idx_1k = 30                         # FREQS[30] = 977.4 Hz
    jpop_band0 = (24099, -38296, 17983, -49482, 21606)
    peak_band = (30671, -56038, 25940, -62264, 30133)
    cases = (
        ("jpop",   {0: {0: jpop_band0,  1: BYPASS}},
                   -2.48),              # board: -2.48 dB @ 977.4 Hz
        ("stage2", {0: {0: jpop_band0,  1: peak_band}},
                   +2.59),              # board: +2.59 dB
        ("stage3", {0: {0: peak_band,   1: peak_band}},
                   +10.13),             # board: +10.13 dB (two active bands)
    )
    for name, coeffs, expected_db in cases:
        got = design_db(idx_1k, 0, coeffs)
        assert abs(got - expected_db) <= 0.02, (
            f"{name}: design @ {FREQS[idx_1k]:.1f} Hz = {got:+.3f} dB, "
            f"board golden {expected_db:+.2f} dB")

    print("selfcheck OK: signed LUT peak + cascade goldens match the board sweep")
    return 0


def delta_table(bank, peaks, coeffs, lut):
    """Per-frequency (f_Hz, meas_dB, design_dB, delta) for one sweep set."""
    rows = []
    for i in range(64):
        in_pk = dds_in_peak(i, bank, lut)
        meas = 20 * math.log10(peaks[i] / in_pk) if peaks[i] else -999.0
        des = design_db(i, bank, coeffs)
        rows.append((FREQS[i], meas, des, meas - des))
    return rows


def collect_peaks(e, bank, sweeps):
    """Poll ch13 until all 64 (freq_idx, peak24) pairs have been seen.

    Returns {freq_idx: peak24}.  Raises RuntimeError if the sweep does not
    complete in `sweeps` window-times (typical cause: not a MEASURE=1
    bitstream -- the ch13 signature is absent in normal builds).
    """
    peaks = {}
    t0 = time.time()
    sweep_time = 64 * STEP_SAMPLES / (2 * FS[bank])
    deadline = sweeps * sweep_time * 2 + 5
    while len(peaks) < 64 and time.time() - t0 < deadline:
        d = decode(13, read32(e, 13)[0])
        if d is not None:
            peaks.setdefault(d["freq_idx"], d["peak24"])
    if len(peaks) < 64:
        raise RuntimeError("only %d/64 frequencies seen -- is this a "
                           "MEASURE=1 bitstream?" % len(peaks))
    return peaks


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--selfcheck", action="store_true",
                    help="check signed LUT + cascade goldens, then exit")
    ap.add_argument("--sweeps", type=int, default=3,
                    help="number of sweep windows to collect (default 3)")
    ap.add_argument("--coeffs FILE", dest="coeffs", metavar="FILE",
                    help="preset JSON (peq_load.py format) to model instead "
                         "of the RTL/state default")
    args = ap.parse_args()
    if args.selfcheck:
        return selfcheck()
    coeffs, src = load_coeffs(args.coeffs)
    print("coeffs source:", src)
    lut = dds_lut()

    e = open_jtag()
    fs = decode(12, read32(e, 12)[0])
    bank = fs["bank"]
    if not fs["detected"]:
        print("WARNING: Fs not detected; bank value may be stale", file=sys.stderr)
    print(f"bank={bank} fs_design={FS[bank]:.0f} Hz (measured {fs['fs_hz']} Hz)")
    for band, (b0, b1, b2, a1, a2) in coeffs[bank].items():
        kind = "bypass" if (b0, b1, b2, a1, a2) == BYPASS else "active"
        print(f"band {band}: {kind}  B0={b0:#x}")

    try:
        peaks = collect_peaks(e, bank, args.sweeps)
    except RuntimeError as exc:
        print(f"ERROR: {exc} (ch13 signature absent in normal builds)",
              file=sys.stderr)
        return 1

    rows = delta_table(bank, peaks, coeffs, lut)
    print(f"\n{'f_Hz':>8} {'meas_dB':>8} {'design_dB':>9} {'delta':>7}")
    for f, meas, des, delta in rows:
        print(f"{f:8.1f} {meas:8.2f} {des:9.2f} {delta:7.2f}")
    worst = max(abs(delta) for *_, delta in rows)
    print(f"\nmax |delta| = {worst:.2f} dB over 64 points")
    return 0


if __name__ == "__main__":
    sys.exit(main())
