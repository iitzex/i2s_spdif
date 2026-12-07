#!/usr/bin/env python3
"""Unified long-run JTAGG watcher for the i2s_spdif diagnostic build.

All monitoring modes share the same ER2 readback/retry logic (jtag_common):

    ch0 = {A5, spdif_mismatch[7:0], spdif_unlock[7:0],
           spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}
    ch1 = {5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}
    ch2 = {C2, spdif_min[3:0], spdif_max[3:0], spdif_anomaly[15:0]}
    ch3 = {C3, b1_min[3:0], b1_max[3:0], b1_anomaly[15:0]}
    ch4 = {C4, spdif_last_bad[7:0], b1_last_bad[7:0],
           spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}

Modes:
    payload  : ch0/ch1/ch4 max counters, CLEAN/ANOMALY summary
               (original jtag_payload_hunt.py behavior)
    anomaly  : ch0 only, baseline/change events with heartbeat
               (original jtag_anomaly_hunt.py behavior)
    interval : ch2/ch3 edge-interval min/max/anomaly counters
               (original jtag_jitter_read.py behavior)

The old script names remain as thin wrappers for backward compatibility.
"""
import argparse
import sys
import time

from jtag_common import (  # noqa: F401  (re-exported for older callers)
    DEFAULT_JTAG_KHZ,
    Ecp5Jtag,
    now,
    open_jtag,
    read_channel,
    read32,
    recover,
    select,
)


MODE_DEFAULTS = {
    "payload": {"seconds": 300.0, "interval": 1.0,
                "log": "/tmp/i2s_payload_hunt.log"},
    "anomaly": {"seconds": 1800.0, "interval": 1.0,
                "log": "/tmp/i2s_anomaly_hunt.log"},
    "interval": {"seconds": 1800.0, "interval": 10.0,
                 "log": "/tmp/i2s_jitter_monitor.log"},
}


def decode_ch0(v):
    if ((v >> 24) & 0xFF) != 0xA5:
        return None
    return {
        "raw": v,
        "mismatch": (v >> 16) & 0xFF,
        "unlock": (v >> 8) & 0xFF,
        "spdif_bad": (v >> 4) & 0xF,
        "b1_bad": v & 0xF,
    }


def decode_ch1(v):
    if ((v >> 24) & 0xFF) != 0x5A:
        return None
    return {
        "raw": v,
        "in_clip": (v >> 16) & 0xF,
        "out_clip": (v >> 12) & 0xF,
        "wr_drop": (v >> 8) & 0xF,
        "rd_und": (v >> 4) & 0xF,
        "in_jump": v & 0xF,
    }


def decode_ch4(v):
    if ((v >> 24) & 0xFF) != 0xC4:
        return None
    return {
        "raw": v,
        "spdif_last": (v >> 16) & 0xFF,
        "b1_last": (v >> 8) & 0xFF,
        "spdif_bad": (v >> 4) & 0xF,
        "b1_bad": v & 0xF,
    }


def decode_interval(v, sig):
    """ch2 (spdif_out) / ch3 (BCLK): {tag, min[3:0], max[3:0], anomaly[15:0]}."""
    if ((v >> 24) & 0xFF) != sig:
        return None
    return {
        "raw": v,
        "min": (v >> 20) & 0xF,
        "max": (v >> 16) & 0xF,
        "cnt": v & 0xFFFF,
    }


def decode_ch2(v):
    return decode_interval(v, 0xC2)


def decode_ch3(v):
    return decode_interval(v, 0xC3)


def run_payload(args):
    e = open_jtag()
    started = time.time()
    reads = 0
    max_d = {}
    for key in ("mismatch", "unlock", "spdif_bad", "b1_bad", "in_clip",
                "out_clip", "wr_drop", "rd_und", "in_jump"):
        max_d[key] = 0
    last_bad = 0

    header = ("time ch0 mismatch unlock spdifbad b1bad | "
              "ch1 in_clip out_clip wr_drop rd_und in_jump | "
              "ch4 spdif_last b1_last")
    print(header)
    with open(args.log, "w") as f:
        f.write(header + "\n")
        while time.time() - started < args.seconds:
            ok, e = select(e, 0)
            d0 = decode_ch0(e.read_er1(bits=32)) if ok else None
            if d0 is None:
                line = "%6.1f ch0 READ/SELECT FAILED" % (time.time() - started)
                print(line, flush=True)
                f.write(line + "\n")
                f.flush()
                e = recover(e)
                time.sleep(args.interval)
                continue

            for key, value in d0.items():
                if key != "raw":
                    max_d[key] = max(max_d[key], value)
            line = ("%6.1f %08X %3d %3d %2d %2d" %
                    (time.time() - started, d0["raw"], d0["mismatch"],
                     d0["unlock"], d0["spdif_bad"], d0["b1_bad"]))

            if reads % 10 == 0:
                d1, e = read_channel(e, 1, decode_ch1)
                if d1 is not None:
                    for key, value in d1.items():
                        if key != "raw":
                            max_d[key] = max(max_d[key], value)
                    line += (" | %08X %2d %2d %2d %2d %2d" %
                             (d1["raw"], d1["in_clip"], d1["out_clip"],
                              d1["wr_drop"], d1["rd_und"], d1["in_jump"]))

                d4, e = read_channel(e, 4, decode_ch4)
                if d4 is not None:
                    last_bad = d4["spdif_last"]
                    line += (" | %08X %3d %3d" %
                             (d4["raw"], d4["spdif_last"], d4["b1_last"]))

            print(line, flush=True)
            f.write(line + "\n")
            f.flush()
            reads += 1
            time.sleep(args.interval)
            _, e = select(e, 0)  # leave ch0 selected for the next ER1 read

    clean = (max_d["mismatch"] == 0 and max_d["unlock"] == 0 and
             max_d["spdif_bad"] == 0 and max_d["b1_bad"] <= 1 and
             max_d["in_clip"] == 0 and max_d["out_clip"] == 0 and
             max_d["wr_drop"] == 0 and max_d["rd_und"] == 0 and
             max_d["in_jump"] == 0)
    summary = ("reads=%d max_mismatch=%d max_unlock=%d "
               "max_d20_bad=%d max_b1_bad=%d "
               "in_clip=%d out_clip=%d wr_drop=%d rd_und=%d in_jump=%d "
               "last_d20_bad=%d RESULT=%s" %
               (reads, max_d["mismatch"], max_d["unlock"],
                max_d["spdif_bad"], max_d["b1_bad"],
                max_d["in_clip"], max_d["out_clip"], max_d["wr_drop"],
                max_d["rd_und"], max_d["in_jump"], last_bad,
                "CLEAN" if clean else "ANOMALY"))
    print(summary, flush=True)
    with open(args.log, "a") as f:
        f.write(summary + "\n")
    e.close()


def run_anomaly(args):
    # ch0 is the ER1 default after TAP reset; do not touch the flaky ER2 mux.
    e = open_jtag()
    v = e.read_er1(bits=32)
    first = decode_ch0(v)
    if first is None:
        raise SystemExit("ch0 signature error: %08X" % v)
    first.pop("raw", None)
    base = dict(first)
    print("baseline", base, flush=True)

    with open(args.log, "w") as log:
        log.write("baseline %r\n" % base)
        t0 = time.time()
        last_heartbeat = 0.0
        events = 0
        bad_sig = 0
        n = 0

        while time.time() - t0 < args.seconds:
            v = e.read_er1(bits=32)
            d = decode_ch0(v)
            n += 1
            if d is None:
                bad_sig += 1
                line = "%s BAD_SIG raw=%08X" % (now(), v)
            else:
                d.pop("raw", None)
                changed = any(d[k] != base[k] for k in d)
                if changed:
                    events += 1
                    line = ("%s EVENT mismatch=%d unlock=%d spdif_bad=%d b1_bad=%d" %
                            (now(), d["mismatch"], d["unlock"],
                             d["spdif_bad"], d["b1_bad"]))
                    base = dict(d)
                else:
                    elapsed = time.time() - t0
                    if elapsed - last_heartbeat >= 10.0:
                        line = ("%s quiet mismatch=%d unlock=%d spdif_bad=%d b1_bad=%d" %
                                (now(), d["mismatch"], d["unlock"],
                                 d["spdif_bad"], d["b1_bad"]))
                        last_heartbeat = elapsed
                    else:
                        time.sleep(args.interval)
                        continue
            print(line, flush=True)
            log.write(line + "\n")
            log.flush()
            time.sleep(args.interval)

        summary = [
            "elapsed=%.1fs reads=%d bad_sig=%d events=%d" %
            (time.time() - t0, n, bad_sig, events),
            "RESULT %s" % ("no anomaly during run"
                           if events == 0 and bad_sig == 0
                           else "anomaly events recorded (see log)"),
        ]
        for s in summary:
            print(s, flush=True)
            log.write(s + "\n")
    e.close()


def run_interval(args):
    """ch2/ch3 edge-interval monitor (original jtag_jitter_read.py).

    Expected intervals (resolution = one mclk cycle = 44.6 ns):
        spdif_out both-edge : 4 / 8 / 12  (1 / 2 / 3 half-cells; 12 = Z/X/Y preamble)
        BCLK  rising  : 8            (BCLK = mclk/8, 50% duty)

    This is NOT a ps jitter meter. It latches gross interval anomalies into
    saturating counters so a ~1 Hz JTAG poll can still see one-shot events.
    Unlike the original reader, ER2 channel selection is verified with
    readback; a failed select prints '--------' instead of a stale value.
    """
    e = open_jtag()
    started = time.time()
    reads = 0
    bad2 = bad3 = 0
    last_print = 0.0
    last = {"spdif": None}

    with open(args.log, "w") as log:
        while time.time() - started < args.seconds:
            v2, e = read32(e, 2)
            v3, e = read32(e, 3)
            reads += 1

            spdif = decode_ch2(v2) if v2 is not None else None
            b1 = decode_ch3(v3) if v3 is not None else None
            if spdif is None:
                bad2 += 1
            if b1 is None:
                bad3 += 1
            if spdif is not None and b1 is not None:
                last["spdif"] = spdif
                last["b1"] = b1

            elapsed = time.time() - started
            if elapsed - last_print >= args.interval:
                if spdif is None or b1 is None:
                    raw2 = "%08X" % v2 if v2 is not None else "--------"
                    raw3 = "%08X" % v3 if v3 is not None else "--------"
                    line = "%s BAD_SIG ch2=%s ch3=%s" % (now(), raw2, raw3)
                else:
                    line = ("%s spdif:min=%d max=%d anomaly=%d | "
                            "b1:min=%d max=%d anomaly=%d" %
                            (now(), spdif["min"], spdif["max"], spdif["cnt"],
                             b1["min"], b1["max"], b1["cnt"]))
                print(line, flush=True)
                log.write(line + "\n")
                log.flush()
                last_print = elapsed
            time.sleep(args.interval)

        elapsed = time.time() - started
        d = last["spdif"]
        b = last["b1"]
        summary = ["elapsed=%.1fs reads=%d bad_sig_ch2=%d bad_sig_ch3=%d" %
                   (elapsed, reads, bad2, bad3)]
        if d is None or b is None:
            summary.append("RESULT INCONCLUSIVE (no valid final sample)")
        elif d["cnt"] == 0 and b["cnt"] == 0 and bad2 == 0 and bad3 == 0:
            summary.append("RESULT PASS: no interval anomaly in %.1fs" % elapsed)
        else:
            summary.append("RESULT ANOMALY: spdif_anomaly=%d b1_anomaly=%d "
                           "(see %s)" % (d["cnt"], b["cnt"], args.log))
        if d is not None:
            summary.append("final spdif: min=%d max=%d anomaly=%d" %
                           (d["min"], d["max"], d["cnt"]))
        if b is not None:
            summary.append("final b1 : min=%d max=%d anomaly=%d" %
                           (b["min"], b["max"], b["cnt"]))
        for s in summary:
            print(s, flush=True)
            log.write(s + "\n")
    e.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mode", choices=sorted(MODE_DEFAULTS), default="payload")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--interval", type=float, default=None)
    ap.add_argument("--log", default=None)
    args = ap.parse_args(argv)

    defaults = MODE_DEFAULTS[args.mode]
    if args.seconds is None:
        args.seconds = defaults["seconds"]
    if args.interval is None:
        args.interval = defaults["interval"]
    if args.log is None:
        args.log = defaults["log"]

    if args.mode == "payload":
        run_payload(args)
    elif args.mode == "interval":
        run_interval(args)
    else:
        run_anomaly(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
