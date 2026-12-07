#!/usr/bin/env python3
"""JTAGG acceptance check for the async FIFO (i2s_spdif build).

Polls the FIFO telemetry channels through jtag_common's fast path and
applies pass/fail criteria per channel. Live path:

    ch1  {5A, in_clip, out_clip, wr_drop, rd_und, in_jump}
    ch5  {C5, peq_clip, ...}            PEQ bypass evidence
    ch8  {F1, fifo_level_min, fifo_level_max}
    ch9  {F2, fifo_level}
    ch10 {F3, wr_gap_sat, wr_gap_max}
    ch11 {F4, peq_clip_cnt}             frozen when PEQ is bypassed
    ch6  {D2, ..., ever_det, valid_cnt} S/PDIF decoder liveness

Criteria (defaults; override via CLI):
    --level-band N     : every level sample within 1024 +/- N   (default 16)
    --seconds T        : observation window                     (default 30)
    --interval S       : poll interval                          (default 0.25)

PASS requires, over the whole window:
    level within band, wr_drop == 0, rd_und == 0, in_jump == 0,
    peq_clip == 0 (bypass), peq_clip_cnt frozen, decoder ever_det == 1.
Recorded (not fail): in_clip/out_clip (source-side), wr_gap_max.
"""
import argparse
import sys
import time

from jtag_channels import SIGNATURES, decode
from jtag_common import DEFAULT_JTAG_KHZ, open_jtag, read32

MIDPOINT = 1024


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--interval", type=float, default=0.25)
    ap.add_argument("--level-band", type=int, default=16)
    ap.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    ap.add_argument("--peq", choices=("off", "on"), default="off",
                    help="off: require peq_clip=0 and frozen clip_cnt; "
                         "on: record PEQ counters only (clip events are "
                         "legal on loud material)")
    args = ap.parse_args()

    e = open_jtag(khz=args.khz)
    started = time.monotonic()
    n = 0
    level_min_seen, level_max_seen = 1 << 30, -1
    level_viol = 0
    fails = {"wr_drop": 0, "rd_und": 0, "in_jump": 0, "peq_clip": 0,
             "decoder_dead": 0, "sig": 0}
    peq_sat_max = 0
    clip_cnt_first = clip_cnt_last = None
    gap_max_seen = 0
    clip_in = clip_out = 0

    try:
        while time.monotonic() - started < args.seconds:
            row = {}
            for ch in (1, 5, 6, 8, 9, 10, 11):
                v, e = read32(e, ch)
                row[ch] = decode(ch, v) if v is not None else None
            n += 1

            # signature sanity: all core channels must decode
            if any(row[c] is None for c in (1, 8, 9, 10, 11)):
                fails["sig"] += 1

            ch1, ch8, ch9 = row[1], row[8], row[9]
            if ch9 is not None:
                lvl = ch9["level"]
                level_min_seen = min(level_min_seen, lvl)
                level_max_seen = max(level_max_seen, lvl)
                if abs(lvl - MIDPOINT) > args.level_band:
                    level_viol += 1
            if ch1 is not None:
                if ch1["wr_drop"]:
                    fails["wr_drop"] += 1
                if ch1["rd_und"]:
                    fails["rd_und"] += 1
                if ch1["in_jump"]:
                    fails["in_jump"] += 1
                clip_in = max(clip_in, ch1["in_clip"])
                clip_out = max(clip_out, ch1["out_clip"])
            if row[5] is not None:
                peq_sat_max = max(peq_sat_max, row[5]["peq_clip"])
            if row[11] is not None:
                cc = row[11]["clip_cnt"]
                if clip_cnt_first is None:
                    clip_cnt_first = cc
                clip_cnt_last = cc
            if row[10] is not None:
                gap_max_seen = max(gap_max_seen, row[10]["gap_max"])
            if row[6] is not None:
                if not row[6]["ever_det"]:
                    fails["decoder_dead"] += 1

            time.sleep(args.interval)
    finally:
        e.close()

    # PEQ bypass: 4-bit sat count must be 0 all window AND the free-running
    # event counter must not advance between first and last poll. With PEQ
    # on (--peq on) clip events are legal behavior, only recorded.
    cnt_delta = ((clip_cnt_last or 0) - (clip_cnt_first or 0)) & 0xFFFFFF
    peq_off = (clip_cnt_first is not None and peq_sat_max == 0
               and cnt_delta == 0)

    peq_desc = ("PEQ bypassed: peq_clip=0 (max %d), clip_cnt frozen "
                "(%d -> %d)" % (peq_sat_max, clip_cnt_first or 0,
                                clip_cnt_last or 0))
    if args.peq == "off":
        checks = [
            ("level within 1024 +/-%d (saw %d..%d, %d violations)"
             % (args.level_band, level_min_seen, level_max_seen, level_viol),
             level_viol == 0 and level_min_seen <= MIDPOINT + args.level_band),
            ("wr_drop == 0 over %d polls" % n, fails["wr_drop"] == 0),
            ("rd_und == 0 over %d polls" % n, fails["rd_und"] == 0),
            ("in_jump == 0 over %d polls" % n, fails["in_jump"] == 0),
            (peq_desc, peq_off),
            ("S/PDIF decoder alive (ever_det=1, %d bad polls)"
             % fails["decoder_dead"], fails["decoder_dead"] == 0),
        ]
    else:
        checks = [
            ("level within 1024 +/-%d (saw %d..%d, %d violations)"
             % (args.level_band, level_min_seen, level_max_seen, level_viol),
             level_viol == 0 and level_min_seen <= MIDPOINT + args.level_band),
            ("wr_drop == 0 over %d polls" % n, fails["wr_drop"] == 0),
            ("rd_und == 0 over %d polls" % n, fails["rd_und"] == 0),
            ("in_jump == 0 over %d polls" % n, fails["in_jump"] == 0),
            ("PEQ counters recorded: peq_sat_max=%d clip_cnt %d -> %d "
             "(delta %d, active biquads legal)"
             % (peq_sat_max, clip_cnt_first or 0, clip_cnt_last or 0,
                cnt_delta), True),
            ("S/PDIF decoder alive (ever_det=1, %d bad polls)"
             % fails["decoder_dead"], fails["decoder_dead"] == 0),
        ]
    print()
    for desc, ok in checks:
        print("  [%s] %s" % ("PASS" if ok else "FAIL", desc))
    print("  recorded: in_clip_max=%d out_clip_max=%d wr_gap_max=%d "
          "sig_errors=%d polls=%d" % (clip_in, clip_out, gap_max_seen,
                                      fails["sig"], n))
    verdict = "FIFO VERIFY: PASS" if all(ok for _, ok in checks) \
        else "FIFO VERIFY: FAIL"
    print(verdict)
    return 0 if verdict.endswith("PASS") else 1


if __name__ == "__main__":
    sys.exit(main())
