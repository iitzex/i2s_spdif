#!/usr/bin/env python3
"""Software-select the BRAM ILA trigger source and (re)arm it.

Writes the ecp5_jtagg_ila control register over ER2 (value 0x70..0x77:
bits[6:4]=111, bit[3]=arm strobe, bits[2:0]=source), then reports
ILA_STATUS / ILA_STATUS2 (which echoes the selected source in bits[2:0]).

Sources (see rtl/ecp5_jtagg_ila.v):
  0 underrun   - spdif_tx elastic-repeat event (default, board build)
  1 peq        - PEQ saturation event
  2 immediate  - trigger constant 1: fires at PRE_MIN (window PRE_MIN+POST)
  3 full       - fires when the pre-trigger region saturates
                 (window = DEPTH, the maximum capture)

The control write leaves auto-rotate mode (like any channel select) and
lands in the channel register, so follow-up reads must reselect a channel
(--wait / status reporting here do that via read32).

Usage:
  python3 ila_ctl.py --source full --arm --channels 14
  python3 ila_ctl.py --source underrun           # restore default
  python3 ila_ctl.py --source full --arm --wait  # poll until frozen
"""
import argparse
import sys
import time

from jtag_common import read32, write_er2

SOURCES = {"underrun": 0, "peq": 1, "immediate": 2, "full": 3}


def read_status(e, channels):
    """Return (status_dict, status2_dict, jtag) or (None, None, e) on error."""
    s, e = read32(e, channels)
    s2, e = read32(e, channels + 2)
    if s is None or s2 is None or (s >> 24) != 0xA6 or (s2 >> 24) != 0xA7:
        return None, None, e
    status = {
        "frozen": (s >> 23) & 1,
        "triggered": (s >> 22) & 1,
        "capture_len": s & 0xFFFF,
    }
    status2 = {
        "trig_offset": (s2 >> 8) & 0xFFFF,
        "ctl_src": s2 & 0x7,
    }
    return status, status2, e


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", choices=sorted(SOURCES), default=None,
                    help="trigger source to select (omit to only report)")
    ap.add_argument("--arm", action="store_true",
                    help="re-arm the ILA with this write")
    ap.add_argument("--channels", type=int, default=14,
                    help="user probe channels before the ILA channels")
    ap.add_argument("--wait", type=float, default=0.0,
                    help="seconds to poll for frozen after arming")
    args = ap.parse_args()

    from jtag_common import open_jtag
    e = open_jtag()

    if args.source is not None:
        value = 0x70 | (0x08 if args.arm else 0x00) | SOURCES[args.source]
        ok, e = write_er2(e, value)
        if not ok:
            print("ERROR: ER2 control write failed", file=sys.stderr)
            return 1
        print("control write: value=%02X source=%s(%d) arm=%d"
              % (value, args.source, SOURCES[args.source], args.arm))

    status, status2, e = read_status(e, args.channels)
    if status is None:
        print("ERROR: ILA_STATUS/STATUS2 not readable (is this an "
              "ecp5_jtagg_ila build?)", file=sys.stderr)
        return 1
    print("status: frozen=%d triggered=%d capture_len=%d"
          % (status["frozen"], status["triggered"], status["capture_len"]))
    print("status2: trig_offset=%d ctl_src=%d"
          % (status2["trig_offset"], status2["ctl_src"]))
    if args.source is not None and status2["ctl_src"] != SOURCES[args.source]:
        print("ERROR: ctl_src readback %d != selected %d"
              % (status2["ctl_src"], SOURCES[args.source]), file=sys.stderr)
        return 1

    if args.wait > 0:
        deadline = time.monotonic() + args.wait
        while time.monotonic() < deadline:
            status, status2, e = read_status(e, args.channels)
            if status and status["frozen"]:
                print("frozen: capture_len=%d trig_offset=%d ctl_src=%d"
                      % (status["capture_len"], status2["trig_offset"],
                         status2["ctl_src"]))
                return 0
            time.sleep(0.2)
        print("ERROR: not frozen after %.1fs" % args.wait, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
