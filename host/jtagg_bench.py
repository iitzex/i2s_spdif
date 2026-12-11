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
    stream : fabric auto-rotate + one continuous DR shift, 11 ER1 words per
             USB packet (needs the streaming ER1 RTL)
    pipe   : same, but 12 ER1 words per packet and the TAP stays in Shift-DR
             between packets; two packets are queued before reading replies
             (hides part of the USB round trip)

Usage:
    python3 host/jtagg_bench.py --mode legacy --seconds 60
    python3 host/jtagg_bench.py --mode burst  --seconds 60
    python3 host/jtagg_bench.py --mode stream --seconds 60
    python3 host/jtagg_bench.py --mode pipe   --seconds 60
    python3 host/jtagg_bench.py --mode ab-stream --seconds 60
    python3 host/jtagg_bench.py --mode ab-pipe   --seconds 60
"""
import argparse
import sys
import time

from jtag_channels import CHANNEL_TAGS, decode
from jtag_common import (DEFAULT_JTAG_KHZ, STREAM_WORDS_FULL, STREAM_WORDS_MAX,
                         open_jtag, read32, read_stream, read_stream_pipe,
                         stream_close)

N_CH = 12
DEPTH = 2   # pipe-mode USB packets queued before reading replies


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
    order_bad = 0
    pos = 0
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
            elif mode == "stream":
                vals, e = read_stream(e, STREAM_WORDS_MAX)
            elif mode == "pipe":
                vals, e = read_stream_pipe(e, STREAM_WORDS_FULL,
                                           depth=DEPTH)
            else:
                vals, e = read32_burst(e, N_CH)
        except Exception as exc:
            errors += 1
            print("TRANSPORT_ERROR %s" % exc, flush=True)
            e = recover(e)
            continue
        for v in vals:
            reads += 1
            ch = decode_tag_only(v) if v is not None else None
            if mode == "pipe":
                # 12-word bodies are exactly one sweep, so every position is
                # known: any offset means a packet was lost or the RTL lost
                # the channel lock.
                exp = pos % N_CH
                pos += 1
                if not (exp == 10 and ch is None) and ch != exp:
                    order_bad += 1
            if v is None:
                tears += 1
                continue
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
    if mode == "pipe":
        stream_close(e)
    elapsed = time.monotonic() - t0
    results[mode] = {
        "sweeps": bucket.sweeps,
        "sweep_rate": bucket.sweeps / elapsed,
        "reads": reads,
        "read_rate": reads / elapsed,
        "scan_rate": reads / N_CH / elapsed,
        "tears": tears,
        "errors": errors,
        "order_bad": order_bad,
        "clip_bad": clip_bad,
        "mm8_bad": mm8_bad,
        "elapsed": elapsed,
    }


def main():
    global read32_burst, recover, DEPTH
    from jtag_common import recover  # noqa: F401

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode",
                    choices=("legacy", "burst", "stream", "pipe", "ab",
                             "ab-stream", "ab-pipe"),
                    default="legacy")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    ap.add_argument("--depth", type=int, choices=(1, 2), default=2,
                    help="pipe mode: USB packets queued before reading (2 "
                         "hides part of the round trip; 1 = plain stream)")
    args = ap.parse_args()
    DEPTH = args.depth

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
    if args.mode in ("ab", "ab-stream", "ab-pipe"):
        other = {"ab": "burst", "ab-stream": "stream",
                 "ab-pipe": "pipe"}[args.mode]
        e = open_jtag(khz=args.khz)
        bench(e, "legacy", args.seconds, results)
        # reopen so both modes start from a fresh TAP/USB state
        try:
            e.close()
        except Exception:
            pass
        e = open_jtag(khz=args.khz)
        bench(e, other, args.seconds, results)
        e.close()
    else:
        e = open_jtag(khz=args.khz)
        bench(e, args.mode, args.seconds, results)
        e.close()

    for mode, r in results.items():
        print("[%s] scans=%.1f/s (%.0f reads/s) reads=%d tears=%d "
              "errors=%d order_bad=%d clip_bad=%d mm8_bad=%d elapsed=%.0fs"
              % (mode, r["scan_rate"], r["read_rate"], r["reads"],
                 r["tears"], r["errors"], r["order_bad"], r["clip_bad"],
                 r["mm8_bad"], r["elapsed"]))
    if "legacy" in results:
        base_scan = results["legacy"]["scan_rate"]
        for mode, r in results.items():
            if mode == "legacy":
                continue
            x = r["scan_rate"] / base_scan if base_scan else 0.0
            print("%s vs legacy: %.2fx full 12-ch scans (%.0f vs %.0f scans/s)"
                  % (mode, x, r["scan_rate"], base_scan))
    return 0


if __name__ == "__main__":
    sys.exit(main())
