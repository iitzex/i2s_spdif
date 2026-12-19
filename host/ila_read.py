#!/usr/bin/env python3
"""Read a frozen BRAM ILA capture over ECP5 JTAGG (dirtyJTAG).

Protocol (see rtl/ecp5_jtagg_ila.v):
  1. read ILA_STATUS  (channel CHANNELS+0) -- rewinds the read pointer
  2. read ILA_STATUS2 (channel CHANNELS+2) -- trig_offset
  3. read ILA_STATUS again (rewind after step 2 moved nothing, but the
     status read is what primes window[0])
  4. select ILA_DATA (channel CHANNELS+1) and shift capture_len*32 bits
     in ONE ER1 scan; words are LSB-first, back to back.

Usage: ila_read.py [--channels 12] [--out capture.csv]
Not yet validated on hardware; the RTL side is covered by
tb/tb_ecp5_jtagg_ila.v.
"""
import argparse
import sys

import jtag_common as jc


ILA_STATUS_MAGIC = 0xA6
ILA_STATUS2_MAGIC = 0xA7


def read_capture(e, channels, slow=False):
    ch_status, ch_data, ch_status2 = channels, channels + 1, channels + 2
    status, e = jc.read32(e, ch_status)
    if status is None or (status >> 24) != ILA_STATUS_MAGIC:
        raise RuntimeError("bad ILA_STATUS: %r" % (status,))
    frozen = (status >> 23) & 1
    triggered = (status >> 22) & 1
    capture_len = status & 0xFFFF
    status2, e = jc.read32(e, ch_status2)
    if status2 is not None and (status2 >> 24) == ILA_STATUS2_MAGIC:
        trig_offset = (status2 >> 8) & 0xFFFF
    else:
        print("warning: bad ILA_STATUS2: %r" % (status2,))
        trig_offset = None
    print("frozen=%d triggered=%d capture_len=%d trig_offset=%s"
          % (frozen, triggered, capture_len, trig_offset))
    if not frozen or capture_len == 0:
        return [], trig_offset, e
    if slow:
        # One 32-bit ER1 read per word.  The ILA advances its read pointer
        # at every ILA_DATA Capture-DR, so sequential reads stream the
        # window in order (status read above primed window[0] via rewind).
        # This path is proven stable for tens of thousands of reads; the
        # single-long-scan path below has twice killed the dirtyJTAG
        # device mid-scan (2026-12-16, 2026-12-19).
        words = []
        for _ in range(capture_len):
            w, e = jc.read32(e, ch_data)
            if w is None:
                raise RuntimeError("ILA_DATA read failed at word %d"
                                   % len(words))
            words.append(w)
        return words, trig_offset, e
    # Rewind + prime window[0], then one long scan on ILA_DATA.
    _, e = jc.read32(e, ch_status)
    ok, e = jc.select(e, ch_data)
    if not ok:
        raise RuntimeError("channel select failed")
    e = jc.load_er1(e)   # select() leaves IR=ER2; no DR access in between
    value = jc.long_er1_scan(e, capture_len * 32)
    words = [(value >> (32 * i)) & 0xFFFFFFFF for i in range(capture_len)]
    return words, trig_offset, e


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--channels", type=int, default=12,
                    help="user probe channels before the ILA channels")
    ap.add_argument("--out", help="write CSV (index,word,trig marker)")
    ap.add_argument("--retries", type=int, default=2,
                    help="whole-capture retries on JTAG/transport errors")
    ap.add_argument("--slow", action="store_true",
                    help="read one 32-bit word per ER1 access instead of a "
                         "single long scan (slower, transport-safe)")
    args = ap.parse_args()

    words = trig_offset = None
    e = None
    for attempt in range(1, args.retries + 1):
        try:
            e = jc.open_jtag()
            words, trig_offset, e = read_capture(e, args.channels,
                                                 slow=args.slow)
            break
        except Exception as exc:
            print("attempt %d/%d failed: %s" % (attempt, args.retries, exc),
                  file=sys.stderr)
            if e is not None:
                try:
                    e.close()
                except Exception:
                    pass
            e = None
    if words is None:
        print("ERROR: capture readout failed after %d attempts"
              % args.retries, file=sys.stderr)
        return 1

    for i, w in enumerate(words):
        mark = " <-- trigger" if i == trig_offset else ""
        print("%4d %08x%s" % (i, w, mark))
    if args.out:
        with open(args.out, "w") as f:
            f.write("index,word,trigger\n")
            for i, w in enumerate(words):
                f.write("%d,%08x,%d\n" % (i, w, 1 if i == trig_offset else 0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
