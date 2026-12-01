#!/usr/bin/env python3
"""Shared JTAGG connection helpers for the i2s_spdif diagnostics.

`dirtyjtag.py` lives outside this repo. Resolution order:

    1. $DIRTYJTAG_PATH - a directory containing dirtyjtag.py, or the file itself
    2. <repo>/looptest - the checkout layout used on this machine

The JTAG clock defaults to 6 MHz (DirtyJTAG); override with $DIRTYJTAG_KHZ.
This module holds only the transport layer (open/recover/select/read).
Channel decoding and CLI live in the callers (`jtag_watch.py`).
"""
import datetime
import os
import sys
import time
from pathlib import Path

DEFAULT_JTAG_KHZ = int(os.environ.get("DIRTYJTAG_KHZ", "6000"))


def _dirtyjtag_dir():
    env = os.environ.get("DIRTYJTAG_PATH")
    if env:
        path = Path(env).expanduser()
        return path.parent if path.suffix == ".py" else path
    return Path(__file__).resolve().parent.parent / "looptest"


sys.path.insert(0, str(_dirtyjtag_dir()))
from dirtyjtag import Ecp5Jtag  # noqa: E402

try:
    from dirtyjtag import reset_device  # noqa: E402
except ImportError:  # older dirtyjtag.py
    def reset_device():
        return None


def now():
    return datetime.datetime.now().strftime("%H:%M:%S")


def open_jtag(khz=None):
    e = Ecp5Jtag(khz=DEFAULT_JTAG_KHZ if khz is None else khz)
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
        e = Ecp5Jtag(khz=DEFAULT_JTAG_KHZ)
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


def read32(e, channel):
    """Select `channel` and read its ER1 word; returns (value|None, jtag)."""
    ok, e = select(e, channel)
    if not ok:
        return None, e
    return e.read_er1(bits=32), e


def read_channel(e, channel, decoder):
    """Select `channel`, read, and decode; returns (decoded|None, jtag)."""
    value, e = read32(e, channel)
    return (decoder(value) if value is not None else None), e
