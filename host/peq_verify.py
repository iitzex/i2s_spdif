#!/usr/bin/env python3
"""Board-verify the PEQ cascade model against the repo presets (P5).

For each preset: load it over JTAG (peq_load protocol), sweep the DDS test
tone (MEASURE build), and compare the measured response against the
quantized-coefficient cascade model from peq_response.py.  Finally restores
the compiled defaults (clear-state) so the board is left in a known state.

Requires a MEASURE=1 bitstream (the sweep tone lives only there):
    make -B flash MEASURE=1
or just use `make verify-peq`, which flashes MEASURE=1, runs all presets
and restores the normal MEASURE=0 audio build.

Exit status is 0 only if every preset's max |delta| stays within --max-delta.
"""
import argparse
import math
import subprocess
import sys
from pathlib import Path

from jtag_common import open_jtag, read32
from jtag_channels import decode
from peq_response import (collect_peaks, dds_in_peak, dds_lut, design_db,
                          load_coeffs, FREQS)

HOST = Path(__file__).resolve().parent
DEFAULT_PRESETS = (
    "presets/verify_bypass.json",    # identity cascade -> ~0 dB everywhere
    "presets/jpop.json",             # single active band, band 1 bypass
    "presets/verify_stage2.json",    # product: jpop band0 x peaking band1
    "presets/verify_stage3.json",    # two active bands: peaking x peaking
)


def load_preset(path):
    """Commit a preset over JTAG via the tested peq_load.py path."""
    cmd = [sys.executable, str(HOST / "peq_load.py"),
           "--load", str(path), "--clear-state"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        raise RuntimeError("peq_load failed for %s" % path)


def restore_defaults():
    """Reload the compiled RTL coefficients (clears runtime state)."""
    cmd = [sys.executable, str(HOST / "peq_load.py"), "--clear-state"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        raise RuntimeError("restore (clear-state) failed")


def verify_preset(path, sweeps, max_delta, verbose):
    """Load -> sweep -> compare against the cascade model. Returns max|delta|."""
    load_preset(path)
    e = open_jtag()
    try:
        fs = decode(12, read32(e, 12)[0])
        bank = fs["bank"]
        peaks = collect_peaks(e, bank, sweeps)
    finally:
        e.close()

    coeffs, _src = load_coeffs(str(path))
    lut = dds_lut()
    worst_i, worst_d = 0, 0.0
    rows = []
    for i in range(64):
        in_pk = dds_in_peak(i, bank, lut)
        meas = 20 * math.log10(peaks[i] / in_pk) if peaks[i] else -999.0
        des = design_db(i, bank, coeffs)
        d = meas - des
        rows.append((FREQS[i], meas, des, d))
        if abs(d) > abs(worst_d):
            worst_i, worst_d = i, d
    ok = abs(worst_d) <= max_delta
    print("%-28s bank=%d  max|delta|=%5.2f dB @ %7.1f Hz  %s"
          % (Path(path).name, bank, abs(worst_d), FREQS[worst_i],
             "PASS" if ok else "FAIL"))
    if verbose:
        print(f"{'f_Hz':>8} {'meas_dB':>8} {'design_dB':>9} {'delta':>7}")
        for f, meas, des, d in rows:
            print(f"{f:8.1f} {meas:8.2f} {des:9.2f} {d:7.2f}")
    return abs(worst_d), ok


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--presets", nargs="*", metavar="FILE",
                    default=list(DEFAULT_PRESETS),
                    help="preset JSONs to verify (default: the repo presets)")
    ap.add_argument("--sweeps", type=int, default=3,
                    help="sweep windows collected per preset (default 3)")
    ap.add_argument("--max-delta", type=float, default=0.10,
                    help="acceptance threshold on max |delta| dB (default 0.10)")
    ap.add_argument("--verbose", action="store_true",
                    help="print the full 64-point table per preset")
    ap.add_argument("--keep", action="store_true",
                    help="keep the last preset loaded (default: restore "
                         "compiled defaults)")
    args = ap.parse_args()

    # preset paths are HOST-relative by default; also accept cwd-relative ones
    presets = []
    for p in args.presets:
        pp = Path(p)
        if not pp.is_absolute() and not pp.exists():
            pp = HOST / p
        presets.append(str(pp))

    results = []
    failed = False
    for p in presets:
        try:
            worst, ok = verify_preset(p, args.sweeps, args.max_delta,
                                      args.verbose)
        except Exception as exc:
            print("%-28s ERROR: %s" % (Path(p).name, exc))
            failed = True
            break                       # board state unknown: stop, then restore
        results.append((p, worst, ok))
        failed |= not ok

    if not args.keep:
        try:
            restore_defaults()
            print("restored compiled defaults (clear-state)")
        except Exception as exc:
            print("WARNING: restore failed: %s" % exc, file=sys.stderr)
            failed = True

    if failed:
        print("VERIFY: FAIL")
        return 1
    print("VERIFY: PASS (%d presets, max|delta| <= %.2f dB)"
          % (len(results), args.max_delta))
    return 0


if __name__ == "__main__":
    sys.exit(main())
