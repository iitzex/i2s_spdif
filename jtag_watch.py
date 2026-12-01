#!/usr/bin/env python3
"""Unified long-run JTAGG watcher for the i2s_spdif diagnostic build.

Both watchers share the same ER2 readback/retry logic and ch0 decoder:

    ch0 = {A5, d20_mismatch[7:0], d20_unlock[7:0],
           d20_bad_cnt[3:0], b1_bad_cnt[3:0]}
    ch1 = {5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}
    ch4 = {C4, d20_last_bad[7:0], b1_last_bad[7:0],
           d20_bad_cnt[3:0], b1_bad_cnt[3:0]}

Modes:
    payload  : every channel, max counters, CLEAN/ANOMALY summary
               (original jtag_payload_hunt.py behavior)
    anomaly  : ch0 only, baseline/change events with heartbeat
               (original jtag_anomaly_hunt.py behavior)

The old script names remain as thin wrappers for backward compatibility.
"""
import argparse
import datetime
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "looptest"))
from dirtyjtag import Ecp5Jtag  # noqa: E402

try:
    from dirtyjtag import reset_device  # noqa: E402
except ImportError:  # older dirtyjtag.py
    def reset_device():
        return None


MODE_DEFAULTS = {
    "payload": {"seconds": 300.0, "log": "/tmp/i2s_payload_hunt.log"},
    "anomaly": {"seconds": 1800.0, "log": "/tmp/i2s_anomaly_hunt.log"},
}


def now():
    return datetime.datetime.now().strftime("%H:%M:%S")


def open_jtag():
    e = Ecp5Jtag(khz=6000)
    print("idcode", hex(e.idcode()), flush=True)
    return e


def recover(e):
    """Try TAP reset, then full USB reset/reopen if the target is wedged."""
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
        e = Ecp5Jtag(khz=6000)
    return e


def select(e, channel):
    """Select an ER2 channel, verifying readback; returns (ok, jtag)."""
    for _ in range(6):
        try:
            if e.select_channel(channel) == channel:
                return True, e
        except Exception:
            pass
        e = recover(e)
    return False, e


def decode_ch0(v):
    if ((v >> 24) & 0xFF) != 0xA5:
        return None
    return {
        "raw": v,
        "mismatch": (v >> 16) & 0xFF,
        "unlock": (v >> 8) & 0xFF,
        "d20_bad": (v >> 4) & 0xF,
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
        "d20_last": (v >> 16) & 0xFF,
        "b1_last": (v >> 8) & 0xFF,
        "d20_bad": (v >> 4) & 0xF,
        "b1_bad": v & 0xF,
    }


def read_channel(e, channel, decoder):
    ok, e = select(e, channel)
    if not ok:
        return None, e
    return decoder(e.read_er1(bits=32)), e


def run_payload(args):
    e = open_jtag()
    started = time.time()
    reads = 0
    max_d = {}
    for key in ("mismatch", "unlock", "d20_bad", "b1_bad", "in_clip",
                "out_clip", "wr_drop", "rd_und", "in_jump"):
        max_d[key] = 0
    last_bad = 0

    header = ("time ch0 mismatch unlock d20bad b1bad | "
              "ch1 in_clip out_clip wr_drop rd_und in_jump | "
              "ch4 d20_last b1_last")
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
                     d0["unlock"], d0["d20_bad"], d0["b1_bad"]))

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
                    last_bad = d4["d20_last"]
                    line += (" | %08X %3d %3d" %
                             (d4["raw"], d4["d20_last"], d4["b1_last"]))

            print(line, flush=True)
            f.write(line + "\n")
            f.flush()
            reads += 1
            time.sleep(args.interval)
            _, e = select(e, 0)  # leave ch0 selected for the next ER1 read

    clean = (max_d["mismatch"] == 0 and max_d["unlock"] == 0 and
             max_d["d20_bad"] == 0 and max_d["b1_bad"] <= 1 and
             max_d["in_clip"] == 0 and max_d["out_clip"] == 0 and
             max_d["wr_drop"] == 0 and max_d["rd_und"] == 0 and
             max_d["in_jump"] == 0)
    summary = ("reads=%d max_mismatch=%d max_unlock=%d "
               "max_d20_bad=%d max_b1_bad=%d "
               "in_clip=%d out_clip=%d wr_drop=%d rd_und=%d in_jump=%d "
               "last_d20_bad=%d RESULT=%s" %
               (reads, max_d["mismatch"], max_d["unlock"],
                max_d["d20_bad"], max_d["b1_bad"],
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
                    line = ("%s EVENT mismatch=%d unlock=%d d20_bad=%d b1_bad=%d" %
                            (now(), d["mismatch"], d["unlock"],
                             d["d20_bad"], d["b1_bad"]))
                    base = dict(d)
                else:
                    elapsed = time.time() - t0
                    if elapsed - last_heartbeat >= 10.0:
                        line = ("%s quiet mismatch=%d unlock=%d d20_bad=%d b1_bad=%d" %
                                (now(), d["mismatch"], d["unlock"],
                                 d["d20_bad"], d["b1_bad"]))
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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mode", choices=sorted(MODE_DEFAULTS), default="payload")
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--log", default=None)
    args = ap.parse_args(argv)

    defaults = MODE_DEFAULTS[args.mode]
    if args.seconds is None:
        args.seconds = defaults["seconds"]
    if args.log is None:
        args.log = defaults["log"]

    if args.mode == "payload":
        run_payload(args)
    else:
        run_anomaly(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
