#!/usr/bin/env python3
"""Backward-compatible entry point for the ch2/ch3 interval watcher.

Logic lives in jtag_watch.py (--mode interval); this wrapper keeps the old
script name and CLI. One behavioral change vs the original reader: ER2
channel selection is now verified with readback, and a failed select prints
'--------' instead of a possibly stale value.
"""
import sys

from jtag_watch import main

if __name__ == "__main__":
    sys.exit(main(["--mode", "interval"] + sys.argv[1:]))
