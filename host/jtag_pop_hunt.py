#!/usr/bin/env python3
"""Live pop/click hunt over JTAGG while audio plays.

Hunts every observable failure mode of the audio path and prints a
wall-clock event timeline for correlation with what the listener hears:

  counters (any change, ~2 ms poll): ch0 mismatch/unlock, ch1
    in_clip/out_clip/wr_drop/rd_und/in_jump, ch2/ch3 edge-interval
    anomaly, ch10 wr_gap, ch11 peq_clip events
  payload (ch6, ~12 k samples/s burst): near-rail spikes, repeated
    samples, quiet-passage discontinuities (see --step-lsb caveat)
  FIFO level (ch9): out-of-band reads

Known observation artifact (do NOT misread as a FIFO fault): the JTAGG
probe bus in ecp5_jtagg_debug.v uses per-bit 2FF with no cross-bit atomicity.
A fast-changing probe value (FIFO level oscillates 1023<->1024 every
~354 ns) is occasionally captured torn, producing impossible single
samples (level 0/256/320/767/1718/1727 -- power-of-2 error patterns)
that recover immediately. Real drains to empty take ~11.6 ms to refill
and would show a ramp in the level trace. This tool traces the level
after every out-of-band read and classifies it as TEAR or SUSTAINED.

Limits: single corrupt subframes are fundamentally hard to see -- the
payload sampler catches 1 in ~7 subframes (83 us spacing), and music
transients dominate step statistics. Counters remain the authoritative
evidence; the payload detectors are correlative only.
"""
import argparse
import statistics
import sys
import time

from jtag_channels import decode
from jtag_common import DEFAULT_JTAG_KHZ, open_jtag, read32, read32_samples

MIDPOINT = 1024
LEVEL_BAND = 16
BURST = 24


def signed(v):
    return v - 65536 if v >= 32768 else v


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seconds", type=float, default=120.0)
    ap.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    ap.add_argument("--step-lsb", type=int, default=20000,
                    help="quiet-passage |delta| threshold between payload "
                         "catches; music transients dominate below ~30k, "
                         "treat hits as candidates not evidence")
    ap.add_argument("--quiet", type=int, default=4000,
                    help="median |sample| below which a passage counts "
                         "as quiet for step detection")
    args = ap.parse_args()

    e = open_jtag(khz=args.khz)
    t0 = time.monotonic()

    def stamp():
        return "%s t=%8.3fs" % (time.strftime("%H:%M:%S"),
                                time.monotonic() - t0)

    def hit(kind, detail):
        print("%s %-12s %s" % (stamp(), kind, detail), flush=True)

    CNT_CH = (0, 1, 2, 3, 10, 11)

    def cnt_of(ch, d):
        if ch == 0:
            return (d["mismatch"] << 8) | d["unlock"]
        if ch in (2, 3):
            return d["cnt"]
        if ch == 1:
            return (d["in_jump"] << 8) | (d["wr_drop"] << 4) | d["rd_und"]
        if ch == 10:
            return d["gap_cnt"]
        return d["clip_cnt"]

    prev_cnt = {}
    for ch in CNT_CH:
        v, e = read32(e, ch)
        prev_cnt[ch] = decode(ch, v)

    prev_s = signed(decode(6, read32(e, 6)[0])["sample"])
    recent_abs = []

    stats = dict(steps=0, spikes=0, lvl_tear=0, lvl_real=0,
                 cnt=0, tears=0)
    lvl_lo, lvl_hi = 1 << 30, -1
    cycles = 0

    try:
        while time.monotonic() - t0 < args.seconds:
            vals, e = read32_samples(e, 6, BURST)
            for v in vals:
                d = decode(6, v)
                if d is None:
                    stats["tears"] += 1
                    continue
                s = signed(d["sample"])
                if prev_s is not None:
                    ctx = statistics.median(recent_abs) if recent_abs else 0
                    jump = abs(s - prev_s)
                    if ctx <= args.quiet and jump >= args.step_lsb:
                        stats["steps"] += 1
                        hit("STEP", "%6d -> %6d (|d|=%d, quiet=%d)"
                            % (prev_s, s, jump, ctx))
                    if abs(s) >= 30000 and ctx <= 15000:
                        stats["spikes"] += 1
                        hit("SPIKE", "sample=%6d" % s)
                recent_abs.append(abs(s))
                if len(recent_abs) > 96:
                    recent_abs.pop(0)
                prev_s = s

            v9, e = read32(e, 9)
            d9 = decode(9, v9)
            if d9 is None or abs(d9["level"] - MIDPOINT) > LEVEL_BAND:
                lvl = None if d9 is None else d9["level"]
                hit("LEVEL_OUT", "level=%s -- tracing" % lvl)
                trace = []
                t_tr = time.monotonic()
                while time.monotonic() - t_tr < 0.05 and len(trace) < 2 * BURST:
                    vs, e = read32_samples(e, 9, BURST)
                    trace += [decode(9, vv)["level"] for vv in vs
                              if decode(9, vv) is not None]
                in_band = trace and all(abs(x - MIDPOINT) <= LEVEL_BAND
                                        for x in trace[-8:])
                if in_band:
                    stats["lvl_tear"] += 1
                    hit("LEVEL_TRACE", "recovered in-band immediately "
                        "(trace %s..%s) -> probe TEAR, not a real drain"
                        % (min(trace), max(trace)))
                else:
                    stats["lvl_real"] += 1
                    hit("LEVEL_TRACE", "SUSTAINED out-of-band: %s" % trace[:16])
            else:
                lvl_lo = min(lvl_lo, d9["level"])
                lvl_hi = max(lvl_hi, d9["level"])

            for ch in CNT_CH:
                v, e = read32(e, ch)
                d = decode(ch, v)
                if d is None:
                    stats["tears"] += 1
                    continue
                if cnt_of(ch, d) != cnt_of(ch, prev_cnt[ch]):
                    stats["cnt"] += 1
                    hit("CNT_CHANGE", "ch%d: %s" % (
                        ch, {k: d[k] for k in d if k != "raw"}))
                prev_cnt[ch] = d
            cycles += 1
    except KeyboardInterrupt:
        pass

    e.close()
    print()
    print("=== pop hunt: %.0fs, %d cycles ===" % (time.monotonic() - t0, cycles))
    print("counter changes:            %4d  (0 = FIFO/source/decoder/PEQ clean)"
          % stats["cnt"])
    print("payload steps (quiet):      %4d  (candidates; transients dominate)"
          % stats["steps"])
    print("payload near-rail spikes:   %4d" % stats["spikes"])
    print("level TEAR / SUSTAINED:     %4d / %d  (tear = observation artifact)"
          % (stats["lvl_tear"], stats["lvl_real"]))
    print("level in-band range:        %d..%d" % (lvl_lo, lvl_hi))
    print("payload/cnt signature tears: %d" % stats["tears"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
