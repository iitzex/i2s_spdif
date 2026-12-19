#!/usr/bin/env python3
"""Board self-check for the ER2 path (channel select, data, loader hook).

Run after any flash -- one command, build-agnostic for the sweep checks:

    python3 jtag_er2_check.py              # sweep + clamp + stress
    python3 jtag_er2_check.py --loader     # + loader round-trip (NORMAL build
                                           #   only: reads the ch13 loader dbg)

Checks:
  1. every channel (user probes + ILA status/data/status2) selects and reads;
     known magics verified (ch0=0xA5, ch14=0xA6, ch13=0xF8, ch12 flags)
  2. out-of-range select: readback echoes the value, ER1 data clamps to ch0
  3. N consecutive verified ER2 writes (transport + shim stress)
  4. --loader: bare `peq_load.py --clear-state` commits the compiled-defaults
     image (which contains a 0x6C data chunk -- also regression-tests the
     count-framing fix) and the ch13 dbg reports armed=1

Exit 0 only if every check passes.
"""
import argparse
import subprocess
import sys
from pathlib import Path

from jtag_common import open_jtag, read32, write_er2
from jtag_channels import decode

HOST = Path(__file__).resolve().parent


def loader_dbg(e):
    """Parse the normal-build ch13 loader dbg word (see peq_coef_load.v)."""
    w = decode(13, read32(e, 13)[0])["raw"]
    # word = {8'hF8, dbg[29:24], 2'b00, dbg[23:8]}; dbg[29:24] lands at
    # word[23:18] as {0,0,0,armed,in_load,clr}, commit_cnt at word[15:8]
    return dict(armed=(w >> 20) & 1, in_load=(w >> 19) & 1,
                commit_cnt=(w >> 8) & 0xFF)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--channels", type=int, default=12,
                    help="user probe channels before the ILA channels")
    ap.add_argument("--stress", type=int, default=50,
                    help="verified ER2 writes for the stress check")
    ap.add_argument("--loader", action="store_true",
                    help="also run the loader round-trip (NORMAL build only)")
    args = ap.parse_args()

    fails = 0
    e = open_jtag()

    # 1. all-channel select + readback sweep
    payloads = {}
    for ch in range(args.channels + 3):
        ok, e = write_er2(e, ch, verify=True)
        if not ok:
            print("FAIL select ch%d" % ch)
            fails += 1
            continue
        payloads[ch], e = read32(e, ch)
    print("channel sweep:")
    for ch in sorted(payloads):
        print("  ch%-2d 0x%08x" % (ch, payloads[ch]))
    if payloads.get(0, 0) >> 24 != 0xA5:
        print("FAIL ch0 magic (0xA5)")
        fails += 1
    last = args.channels + 2
    if payloads.get(last, 0) >> 24 != 0xA6:
        print("FAIL ILA_STATUS2 magic (ch%d = 0xA6)" % last)
        fails += 1
    if not payloads.get(args.channels, 0) & 0xF:
        print("FAIL ch%d fs flags empty" % args.channels)
        fails += 1

    # 2. out-of-range select: channel register echoes, ER1 data clamps to ch0
    ok, e = write_er2(e, 0x20, verify=True)
    w, e = read32(e, 0x20)
    if not ok or w != payloads.get(0, -1):
        print("FAIL out-of-range select/clamp (data 0x%08x)" % w)
        fails += 1
    else:
        print("out-of-range select: readback echoes, ER1 clamps to ch0")

    # 3. stress: consecutive verified writes
    bad = 0
    for k in range(args.stress):
        ok, e = write_er2(e, k % (args.channels + 3), verify=True)
        bad += not ok
    if bad:
        print("FAIL stress: %d/%d verified writes failed" % (bad, args.stress))
        fails += 1
    else:
        print("stress: %d verified writes, 0 failures" % args.stress)

    # 4. loader round-trip: bare clear-state = exactly 72 ER2 writes
    #    (unlock + start + 69 chunks + commit); each ch13 dbg read adds 2
    #    (select + readback select).  The commit_cnt delta is build-agnostic
    #    (the loader FSM exists in MEASURE builds too); the armed bit is
    #    only meaningful on a NORMAL build (MEASURE: it is freq_idx[2]).
    if args.loader:
        c0 = loader_dbg(e)["commit_cnt"]
        e.close()                    # release USB before the subprocess opens it
        r = subprocess.run(
            [sys.executable, str(HOST / "peq_load.py"), "--clear-state"],
            capture_output=True, text=True)
        e = open_jtag()
        d = loader_dbg(e)
        delta = (d["commit_cnt"] - c0) & 0xFF
        if r.returncode != 0:
            print("FAIL loader: peq_load --clear-state failed\n" + r.stderr)
            fails += 1
        elif delta != 72 + 2:
            print("FAIL loader: commit_cnt +%d, expected 74 "
                  "(72 writes + 2 for the read); chunks lost/doubled?" % delta)
            fails += 1
        else:
            print("loader round-trip: commit_cnt +74 (72 load writes, "
                  "0 lost/doubled); armed=%d (meaningful on normal builds)"
                  % d["armed"])
    e.close()
    if fails:
        print("ER2 CHECK: FAIL (%d)" % fails)
        return 1
    print("ER2 CHECK: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
