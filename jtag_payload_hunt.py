#!/usr/bin/env python3
"""Backward-compatible entry point for the payload watcher.

Logic lives in jtag_watch.py; this wrapper keeps the old script name/CLI.
"""
import sys

from jtag_watch import main

if __name__ == "__main__":
    sys.exit(main(["--mode", "payload"] + sys.argv[1:]))
