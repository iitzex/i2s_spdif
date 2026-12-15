#!/usr/bin/env python3
"""JTAGG throughput benchmark: legacy select+read vs auto-rotate burst.

Both modes measure the SAME semantic: a full 12-channel sweep = one value
from every channel ch0..ch11, bucketed by signature tag (tags are unique,
so no positional alignment is required). This makes legacy and burst
numbers directly comparable.

Modes:
    legacy : one USB packet per channel (read32 select+read), as shipped
    burst  : fabric auto-rotate (ER2 write 127 enables; every ER1 read
             returns the next channel), 3 ER1 reads per USB packet

Usage:
    python3 host/jtagg_bench.py --mode legacy --seconds 60
    python3 host/jtagg_bench.py --mode burst  --seconds 60
"""
import argparse
import sys
import time

from jtag_channels import CHANNEL_TAGS, decode
from jtag_common import DEFAULT_JTAG_KHZ, open_jtag, read32

N_CH = 12


class Bucket:
    """Collects tagged reads until all N_CH channels have been seen once."""

    def __init__(self):
        self.pending = set(range(N_CH))
        self.sweeps = 0
        self.incomplete = 0

    def feed(self, ch):
        """ch: decoded channel index or None (sig/transport miss)."""
        if ch is None:
            return
        self.pending.discard(ch)
        if not self.pending:
            self.sweeps += 1
            self.pending = set(range(N_CH))

    def rate(self, elapsed):
        return self.sweeps / elapsed if elapsed else 0.0


def decode_tag_only(value):
    """Return the channel index whose tag matches, or None.

    Uses the signature table only; per-channel decodes are done by the
    caller for the correctness gates.
    """
    for ch in range(N_CH):
        if CHANNEL_TAGS[ch] is not None and (value >> CHANNEL_TAGS[ch][1]) \
                == CHANNEL_TAGS[ch][0]:
            return ch
    return None


def bench(e, mode, seconds, results):
    """Common loop: read channels, bucket by tag, run correctness gates."""
    t0 = time.monotonic()
    bucket = Bucket()
    reads = 0
    errors = 0
    tears = 0
    last_clip = None
    clip_bad = 0
    mm8_bad = 0
    while time.monotonic() - t0 < seconds:
        try:
            if mode == "legacy":
                vals = []
                for ch in range(N_CH):
                    v, e = read32(e, ch)
                    if v is None:
                        raise RuntimeError("read32 ch%d -> None" % ch)
                    vals.append(v)
            else:
                vals, e = read32_burst(e, N_CH)
        except Exception as exc:
            errors += 1
            print("TRANSPORT_ERROR %s" % exc, flush=True)
            e = recover(e)
            continue
        for v in vals:
            reads += 1
            if v is None:
                tears += 1
                continue
            ch = decode_tag_only(v)
            bucket.feed(ch)
            d = decode(ch, v) if ch is not None else None
            if d is None:
                tears += 1
                continue
            if ch == 11:
                c = d["clip_cnt"]
                if last_clip is not None:
                    delta = (c - last_clip) & 0xFFFFFF
                    if delta > 1000000:
                        clip_bad += 1  # counter went backwards (not a reset)
                last_clip = c
            if ch == 8 and d["min"] > d["max"]:
                mm8_bad += 1
    elapsed = time.monotonic() - t0
    results[mode] = {
        "sweeps": bucket.sweeps,
        "sweep_rate": bucket.sweeps / elapsed,
        "reads": reads,
        "read_rate": reads / elapsed,
        "tears": tears,
        "errors": errors,
        "clip_bad": clip_bad,
        "mm8_bad": mm8_bad,
        "elapsed": elapsed,
    }


def main():
    global read32_burst, recover
    from jtag_common import recover  # noqa: F401

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=("legacy", "burst", "ab"),
                    default="legacy")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    args = ap.parse_args()

    if args.mode in ("burst", "ab"):
        try:
            from jtag_common import read32_burst  # only exists after option C
        except ImportError:
            print("burst mode not available: jtag_common.read32_burst missing",
                  file=sys.stderr)
            if args.mode == "burst":
                return 1
            args.mode = "legacy"

    results = {}
    if args.mode == "ab":
        e = open_jtag(khz=args.khz)
        bench(e, "legacy", args.seconds, results)
        # reopen so both modes start from a fresh TAP/USB state
        try:
            e.close()
        except Exception:
            pass
        e = open_jtag(khz=args.khz)
        bench(e, "burst", args.seconds, results)
        e.close()
    else:
        e = open_jtag(khz=args.khz)
        bench(e, args.mode, args.seconds, results)
        e.close()

    for mode, r in results.items():
        print("[%s] sweeps=%d (%.1f/s) reads=%d (%.1f/s) tears=%d "
              "errors=%d clip_bad=%d mm8_bad=%d elapsed=%.0fs"
              % (mode, r["sweeps"], r["sweep_rate"], r["reads"],
                 r["read_rate"], r["tears"], r["errors"], r["clip_bad"],
                 r["mm8_bad"], r["elapsed"]))
    if "legacy" in results and "burst" in results:
        speedup = results["burst"]["sweep_rate"] / \
            results["legacy"]["sweep_rate"]
        print("sweep speedup: %.2fx" % speedup)
    return 0


if __name__ == "__main__":
    sys.exit(main())
