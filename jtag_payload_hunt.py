#!/usr/bin/env python3
"""Long-run JTAG watcher for the d20 payload-integrity diagnostic build.

ch0 = {A5, d20_mismatch[7:0], d20_unlock[7:0], d20_bad_cnt[3:0], b1_bad_cnt[3:0]}
ch1 = {5A, in_clip, out_clip, wr_drop, rd_und, in_jump}
ch4 = {C4, d20_last_bad[7:0], b1_last_bad[7:0], d20_bad_cnt[3:0], b1_bad_cnt[3:0]}

The ER2 channel mux is unreliable in this P&R; every selection is verified by
reading ER2 back. If verification fails, retry after a TAP reset.
"""
import argparse
import sys
import time

sys.path.insert(0, "/Users/qn/Code/ecp5/looptest")
from dirtyjtag import Ecp5Jtag, reset_device  # noqa: E402


def select(e, channel):
    for attempt in range(6):
        try:
            if e.select_channel(channel) == channel:
                return True
        except Exception:
            pass
        try:
            e.jtag.tap_reset()
        except Exception:
            try:
                e.close()
            except Exception:
                pass
            try:
                reset_device()
            except Exception:
                pass
            time.sleep(0.2)
            try:
                e = Ecp5Jtag(khz=6000)
            except Exception:
                pass
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=int, default=300)
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--log", default="/tmp/i2s_payload_hunt.log")
    args = ap.parse_args()

    e = Ecp5Jtag(khz=6000)
    print("idcode", hex(e.idcode()))
    started = time.time()
    reads = 0
    max_mismatch = max_unlock = 0
    max_d20_bad = max_b1_bad = 0
    max_in_clip = max_out_clip = max_wr_drop = max_rd_und = max_in_jump = 0
    last_bad = 0

    with open(args.log, "w") as f:
        header = ("time ch0 mismatch unlock d20bad b1bad | "
                  "ch1 in_clip out_clip wr_drop rd_und in_jump | "
                  "ch4 d20_last b1_last")
        print(header)
        f.write(header + "\n")
        while time.time() - started < args.seconds:
            line = None
            if select(e, 0):
                v0 = e.read_er1(bits=32)
                if (v0 >> 24) & 0xFF == 0xA5:
                    mis = (v0 >> 16) & 0xFF
                    unl = (v0 >> 8) & 0xFF
                    d20_bad = (v0 >> 4) & 0xF
                    b1_bad = v0 & 0xF
                    max_mismatch = max(max_mismatch, mis)
                    max_unlock = max(max_unlock, unl)
                    max_d20_bad = max(max_d20_bad, d20_bad)
                    max_b1_bad = max(max_b1_bad, b1_bad)
                    line = ("%6.1f %08X %3d %3d %2d %2d" %
                            (time.time() - started, v0, mis, unl,
                             d20_bad, b1_bad))
            if line is None:
                line = "%6.1f ch0 READ/SELECT FAILED" % (time.time() - started)
                print(line)
                f.write(line + "\n")
                f.flush()
                try:
                    e.jtag.tap_reset()
                except Exception:
                    try:
                        e.close()
                    except Exception:
                        pass
                    time.sleep(0.2)
                    e = Ecp5Jtag(khz=6000)
                time.sleep(args.interval)
                continue

            if reads % 10 == 0 and select(e, 1):
                v1 = e.read_er1(bits=32)
                if (v1 >> 24) & 0xFF == 0x5A:
                    ic = (v1 >> 16) & 0xF
                    oc = (v1 >> 12) & 0xF
                    wd = (v1 >> 8) & 0xF
                    ru = (v1 >> 4) & 0xF
                    ij = v1 & 0xF
                    max_in_clip = max(max_in_clip, ic)
                    max_out_clip = max(max_out_clip, oc)
                    max_wr_drop = max(max_wr_drop, wd)
                    max_rd_und = max(max_rd_und, ru)
                    max_in_jump = max(max_in_jump, ij)
                    line += (" | %08X %2d %2d %2d %2d %2d" %
                             (v1, ic, oc, wd, ru, ij))

            if reads % 10 == 0 and select(e, 4):
                v4 = e.read_er1(bits=32)
                if (v4 >> 24) & 0xFF == 0xC4:
                    d20_last = (v4 >> 16) & 0xFF
                    b1_last = (v4 >> 8) & 0xFF
                    last_bad = d20_last
                    line += (" | %08X %3d %3d" %
                             (v4, d20_last, b1_last))
            print(line)
            f.write(line + "\n")
            f.flush()
            reads += 1
            time.sleep(args.interval)

            # Keep ch0 selected for the next ER1 read.
            select(e, 0)

    clean = (max_mismatch == 0 and max_unlock == 0 and
             max_d20_bad == 0 and max_b1_bad <= 1 and
             max_in_clip == 0 and max_out_clip == 0 and
             max_wr_drop == 0 and max_rd_und == 0 and max_in_jump == 0)
    summary = ("reads=%d max_mismatch=%d max_unlock=%d "
               "max_d20_bad=%d max_b1_bad=%d "
               "in_clip=%d out_clip=%d wr_drop=%d rd_und=%d in_jump=%d "
               "last_d20_bad=%d RESULT=%s" %
               (reads, max_mismatch, max_unlock,
                max_d20_bad, max_b1_bad,
                max_in_clip, max_out_clip, max_wr_drop, max_rd_und,
                max_in_jump, last_bad,
                "CLEAN" if clean else "ANOMALY"))
    print(summary)
    with open(args.log, "a") as f:
        f.write(summary + "\n")
    e.close()


if __name__ == "__main__":
    main()
