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

Usage: python3 peq_response.py [--sweeps 3]
"""
import argparse
import cmath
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
FREQS = [100.0 * (12000.0 / 100.0) ** (i / 63) for i in range(64)]
STEP_SAMPLES = 1024
SETTLE_SAMPLES = 256
LUT_N = 1024
AMP_SHIFT = 6


def load_banks(path=PEQ_RTL):
    """Read the quantized Q8.15 coefficients from rtl/peq_stereo.v.

    The tool must follow whatever EQ is currently in the RTL, so no
    coefficients are hardcoded here (that would bake one EQ preference into
    the generic measurement instrument).
    """
    text = Path(path).read_text()
    raw = {0: {}, 1: {}}
    for name, suffix, hexval in COEF_RE.findall(text):
        bank = 1 if suffix else 0
        val = int(hexval, 16)
        if val & 0x800000:          # 24-bit two's complement -> signed int
            val -= 1 << 24
        raw[bank][name] = val
    banks = {}
    for bank, signed in ((0, "44.1 kHz"), (1, "48 kHz")):
        missing = [n for n in COEF_NAMES if n not in raw[bank]]
        if missing:
            raise RuntimeError(f"{path}: {signed} bank missing {missing}")
        banks[bank] = tuple(raw[bank][n] for n in COEF_NAMES)
    return banks


def dds_lut():
    """The DDS sine LUT, sign-corrected; read once per invocation."""
    with open("rtl/dds_lut_1024x16.hex") as f:
        return [int(x, 16) for x in f.read().split()]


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


def design_db(f_idx, bank, banks):
    """Analytic float-model response of the quantized biquad at f_idx."""
    b0, b1, b2, a1, a2 = [x / 32768 for x in banks[bank]]
    w = 2 * math.pi * FREQS[f_idx] / FS[bank]
    B = b0 + b1 * cmath.exp(-1j * w) + b2 * cmath.exp(-2j * w)
    A = 1 + a1 * cmath.exp(-1j * w) + a2 * cmath.exp(-2j * w)
    return 20 * math.log10(abs(B / A))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sweeps", type=int, default=3,
                    help="number of sweep windows to collect (default 3)")
    args = ap.parse_args()
    banks = load_banks()
    lut = dds_lut()

    e = open_jtag()
    fs = decode(12, read32(e, 12)[0])
    bank = fs["bank"]
    if not fs["detected"]:
        print("WARNING: Fs not detected; bank value may be stale", file=sys.stderr)
    print(f"bank={bank} fs_design={FS[bank]:.0f} Hz (measured {fs['fs_hz']} Hz)")

    peaks = {}
    t0 = time.time()
    sweep_time = 64 * STEP_SAMPLES / (2 * FS[bank])
    while len(peaks) < 64 and time.time() - t0 < args.sweeps * sweep_time * 2 + 5:
        d = decode(13, read32(e, 13)[0])
        if d is not None:
            peaks.setdefault(d["freq_idx"], d["peak24"])

    if len(peaks) < 64:
        print(f"ERROR: only {len(peaks)}/64 frequencies seen -- is this a "
              f"MEASURE=1 bitstream? (ch13 signature absent in normal builds)")
        return 1

    print(f"\n{'f_Hz':>8} {'meas_dB':>8} {'design_dB':>9} {'delta':>7}")
    worst = 0.0
    for i in range(64):
        in_pk = dds_in_peak(i, bank, lut)
        meas = 20 * math.log10(peaks[i] / in_pk) if peaks[i] else -999
        des = design_db(i, bank, banks)
        delta = meas - des
        worst = max(worst, abs(delta))
        print(f"{FREQS[i]:8.1f} {meas:8.2f} {des:9.2f} {delta:7.2f}")
    print(f"\nmax |delta| = {worst:.2f} dB over 64 points")
    return 0


if __name__ == "__main__":
    sys.exit(main())
