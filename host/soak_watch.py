#!/usr/bin/env python3
"""Soak-test watcher: poll all JTAG diagnostic channels and flag anomalies.

Successor to the one-off 15-minute watch loop (jtag_fifo_watch.py covers the
FIFO waterline specifically).  Channel decoding is fully driven by
jtag_channels.decode() signature matching, so builds where ch12/ch13 change
meaning (ref_stability_mon -> fs_detect/MEASURE) do not break it.

Sticky counters (ch0-ch5, ch10) only clear on POR, so the first snapshot is
the baseline and any later increase is an event.  ch11 (peq_clip24) is
free-running, so it uses a per-poll delta instead.

Anomaly = any sticky counter increased, a PEQ clip delta, FIFO EMPTY, a
previously-locking S/PDIF decoder losing lock, or fs_detect dropping out.
A PEQ bank switch is recorded but NOT an anomaly (legit source change).

Exit code: 0 clean, 2 anomalies seen, 1 could not talk to the board.

Usage:
  python3 soak_watch.py --seconds 900 --interval 1 \
      --log /tmp/soak.log --csv /tmp/soak.csv
"""
import argparse
import csv
import datetime
import time

from jtag_channels import decode
from jtag_common import DEFAULT_JTAG_KHZ, open_jtag, read32

# Channel -> dict of sticky (POR-cleared-only) counter fields to baseline.
STICKY = {
    0: ("mismatch", "unlock", "spdif_bad", "b1_bad"),
    1: ("in_clip", "out_clip", "wr_drop", "rd_und", "in_jump"),
    2: ("cnt",),
    3: ("cnt",),
    4: ("spdif_bad", "b1_bad"),
    5: ("peq_clip",),
    10: ("gap_cnt",),
}
FREE_CHANNELS = (7, 13)          # probed but optional (encoder / MEASURE)


class Soak:
    def __init__(self):
        self.baseline = {}       # (ch, field) -> first value
        self.events = {}         # name -> count of anomaly polls
        self.clip_prev = None    # free-running PEQ clip counter
        self.lock_seen = False
        self.source_seen = False
        self.bank = None

    def note(self, name):
        self.events[name] = self.events.get(name, 0) + 1

    def anomalies(self):
        return sorted(self.events)

    def process(self, values, clip_raw):
        """Update state; returns (line_extra, anomaly_names)."""
        anomalies = []
        extra = {}

        for ch, fields in STICKY.items():
            if ch not in values:
                continue
            for f in fields:
                key = (ch, f)
                val = values[ch][f]
                if key not in self.baseline:
                    self.baseline[key] = val
                elif val != self.baseline[key]:
                    anomalies.append("ch%d.%s %d->%d"
                                     % (ch, f, self.baseline[key], val))
                    self.baseline[key] = val   # report each rise once

        # Free-running PEQ clip counter: per-poll delta.
        if self.clip_prev is not None:
            d = (clip_raw - self.clip_prev) & 0xFFFFFF
            if d > 1000000:              # counter reset (reconfig)
                d = 0
            if d:
                anomalies.append("peq_clip_delta=%d" % d)
                extra["peq_clip_now"] = d
        self.clip_prev = clip_raw

        ch6 = values.get(6)
        if ch6:
            extra["lock"] = ch6["lock"]
            extra["ever_det"] = ch6["ever_det"]
            if ch6["lock"] or ch6["ever_det"]:
                self.source_seen = True
            if ch6["lock"]:
                self.lock_seen = True
            elif self.lock_seen:
                anomalies.append("spdif_lock_lost")

        ch12 = values.get(12)
        if ch12 and "fs_hz" in ch12:
            extra["fs_hz"] = ch12["fs_hz"]
            extra["bank"] = ch12["bank"]
            if ch12["detected"]:
                self.source_seen = True
            elif self.source_seen:
                anomalies.append("fs_detect_lost")
            if ch12["bank"] != self.bank:
                if self.bank is not None:
                    extra["bank_change"] = "%d->%d" % (self.bank,
                                                       ch12["bank"])
                self.bank = ch12["bank"]

        if not self.source_seen:
            # No I2S source at all (e.g. player stopped): not a datapath
            # fault, so FIFO empty in this state is expected.
            extra["source"] = "none"

        return extra, anomalies


def snapshot(jtag, absent):
    """Read every diagnostic channel; signature mismatch -> marked absent."""
    values = {}
    for ch in sorted(set(STICKY) | {6, 8, 9, 10, 11} | set(FREE_CHANNELS)):
        if ch in absent:
            continue
        value, jtag = read32(jtag, ch)
        d = decode(ch, value)
        if d is None:
            absent.add(ch)
            continue
        values[ch] = d
    return values, jtag


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="stop after this many seconds; 0 runs until Ctrl-C")
    ap.add_argument("--interval", type=float, default=1.0)
    ap.add_argument("--log", default="/tmp/i2s_spdif_soak.log",
                    help="text log file (append)")
    ap.add_argument("--csv", help="optional CSV file (append)")
    ap.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    args = ap.parse_args()
    if args.interval <= 0 or args.seconds < 0:
        ap.error("--interval must be positive and --seconds non-negative")

    soak = Soak()
    absent = set()
    jtag = None
    started = time.monotonic()
    exit_code = 0
    try:
        with open(args.log, "a", buffering=1) as log, \
                _maybe_csv(args.csv) as csvf:
            while args.seconds == 0 or time.monotonic() - started < args.seconds:
                ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
                try:
                    if jtag is None:
                        jtag = open_jtag(khz=args.khz)
                    values, jtag = snapshot(jtag, absent)
                except Exception as exc:
                    print("%s JTAG_ERROR %s" % (ts, exc), flush=True)
                    log.write("%s JTAG_ERROR %s\n" % (ts, exc))
                    if jtag is not None:
                        try:
                            jtag.close()
                        except Exception:
                            pass
                    jtag = None
                    exit_code = exit_code or 1
                    time.sleep(args.interval)
                    continue

                level = values.get(9, {}).get("level", -1)
                ch11 = values.get(11, {}).get("clip_cnt", 0)
                extra, anomalies = soak.process(values, ch11)
                if level == 0 and not extra.get("source") == "none":
                    anomalies.append("fifo_empty")

                if anomalies:
                    exit_code = 2
                    for name in anomalies:
                        soak.note(name.split()[0])

                line = "%s fifo=%s %s" % (ts, level,
                                          " ".join("%s=%s" % kv
                                                   for kv in sorted(extra.items())))
                if anomalies:
                    line += "  ANOMALY: " + "; ".join(anomalies)
                print(line, flush=True)
                log.write(line + "\n")
                if csvf is not None:
                    row = {"ts": ts, "fifo_level": level, "clip24": ch11}
                    for ch, d in values.items():
                        for k, v in d.items():
                            if k != "raw":
                                row["ch%d_%s" % (ch, k)] = v
                    csvf.write(row)
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("stopped", flush=True)
    finally:
        if jtag is not None:
            jtag.close()

    print("soak summary: anomalies=%s absent_channels=%s exit=%d"
          % (soak.anomalies() or "none", sorted(absent), exit_code),
          flush=True)
    return exit_code


class _maybe_csv:
    """csv.DictWriter context manager; None path -> null context."""

    def __init__(self, path):
        self.path = path
        self.f = None

    def __enter__(self):
        if self.path:
            self.f = open(self.path, "a", newline="")
            self.w = csv.DictWriter(self.f, fieldnames=None)
            # header written lazily on first row (fields discovered then)
            self.wrote_header = False
        return self

    def write(self, row):
        if self.f is None:
            return
        if not self.wrote_header:
            self.w.fieldnames = list(row)
            self.w.writeheader()
            self.wrote_header = True
        self.w.writerow(row)

    def __exit__(self, *exc):
        if self.f:
            self.f.close()
        return False


if __name__ == "__main__":
    import sys
    sys.exit(main())
