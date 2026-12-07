#!/usr/bin/env python3
"""Continuously log FIFO waterline and audio error counters over JTAGG."""
import argparse
import datetime
import time

from jtag_common import DEFAULT_JTAG_KHZ, Ecp5Jtag, read32

# Scratch for the per-poll delta of the free-running PEQ clip counter.
_prev_clip = {"v": None}

# Must match ref_stability_mon.v: gate = 2^24 CLK25 cycles, CLK25 = 25 MHz.
GATE_CYCLES = 1 << 24
REF_HZ = 25_000_000
NOM_MCLK_HZ = 22_579_200  # 512 * 44.1 kHz


def read_channel(jtag, channel, signature):
    value, jtag = read32(jtag, channel)
    if value is None:
        raise RuntimeError("JTAG read failed on channel %d" % channel)
    actual_signature = (value >> 16) if channel == 5 else (value >> 24)
    if actual_signature != signature:
        raise RuntimeError(
            "JTAG channel %d signature mismatch: %08X" % (channel, value)
        )
    return value, jtag


def connect(khz):
    jtag = Ecp5Jtag(khz=khz)
    jtag.jtag.tap_reset()
    print("connected idcode=%08X" % jtag.idcode(), flush=True)
    return jtag


def snapshot(jtag):
    values = {}
    for channel, signature in (
        (0, 0xA5),
        (1, 0x5A),
        (3, 0xC3),
        (5, 0x00C5),
        (8, 0xF1),
        (9, 0xF2),
        (10, 0xF3),
        (11, 0xF4),
        (12, 0xF5),
        (13, 0xF6),
    ):
        values[channel], jtag = read_channel(jtag, channel, signature)

    ch0 = values[0]
    ch1 = values[1]
    ch3 = values[3]
    ch5 = values[5]
    ch8 = values[8]
    ch9 = values[9]
    ch10 = values[10]
    ch11 = values[11]
    ch12 = values[12]
    ch13 = values[13]
    level = (ch9 >> 8) & 0xFFF
    low, high = (ch8 >> 12) & 0xFFF, ch8 & 0xFFF
    gap_cnt = (ch10 >> 16) & 0xFF
    gap_max = ch10 & 0xFFFF
    bclk_iv_max = (ch3 >> 16) & 0xF

    # Free-running PEQ clip counter: raw value + per-poll delta.  A nonzero
    # delta means the PEQ is clipping *right now*, unlike the sticky 4-bit
    # peq_clip which saturates at 15.
    clip_raw = ch11 & 0xFFFFFF
    prev_clip = _prev_clip["v"]
    if prev_clip is None:
        clip_now = 0
    else:
        clip_now = (clip_raw - prev_clip) & 0xFFFFFF
        if clip_now > 1000000:      # counter reset (FPGA reconfigured)
            clip_now = 0
    _prev_clip["v"] = clip_raw

    # Source MCLK frequency/stability vs the independent 25 MHz oscillator.
    # Absolute ppm is relative to CLK25's own (unnominal) 25 MHz.
    clk_edges = ch12 & 0xFFFFFF
    clk_gate_cnt = (ch13 >> 16) & 0xFF
    clk_spread = ch13 & 0xFFFF
    if clk_edges:
        clk_mhz = REF_HZ * clk_edges / GATE_CYCLES / 1e6
        clk_ppm = (clk_mhz * 1e6 - NOM_MCLK_HZ) / NOM_MCLK_HZ * 1e6
        clk_spread_ppm = clk_spread / clk_edges * 1e6
    else:
        clk_mhz = clk_ppm = clk_spread_ppm = 0.0

    if level == 0:
        state = "EMPTY"
    elif abs(level - 1024) <= 16:
        state = "MIDPOINT"
    elif level < 1024:
        state = "LOW/REFILL"
    else:
        state = "HIGH"

    return (
        "%s state=%s fifo=%d min=%d max=%d "
        "wr_drop=%d rd_und=%d in_clip=%d out_clip=%d in_jump=%d "
        "peq_clip=%d spdif_mismatch=%d spdif_unlock=%d bclk_bad=%d "
        "wr_gap_cnt=%d wr_gap_max=%d bclk_iv_max=%d "
        "peq_clip_now=%d peq_clip24=%d "
        "clk_edges=%d clk_mhz=%.3f clk_ppm=%.1f "
        "clk_spread=%d clk_spread_ppm=%.1f clk_gates=%d"
        % (
            datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            state,
            level,
            low,
            high,
            (ch1 >> 8) & 0xF,
            (ch1 >> 4) & 0xF,
            (ch1 >> 16) & 0xF,
            (ch1 >> 12) & 0xF,
            ch1 & 0xF,
            (ch5 >> 8) & 0xF,
            (ch0 >> 16) & 0xFF,
            (ch0 >> 8) & 0xFF,
            ch3 & 0xFFFF,
            gap_cnt,
            gap_max,
            bclk_iv_max,
            clip_now,
            clip_raw,
            clk_edges,
            clk_mhz,
            clk_ppm,
            clk_spread,
            clk_spread_ppm,
            clk_gate_cnt,
        ),
        jtag,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--seconds", type=float, default=0.0,
                        help="stop after this many seconds; 0 runs until interrupted")
    parser.add_argument("--log", default="/tmp/i2s_fifo_watch.log")
    parser.add_argument("--khz", type=int, default=DEFAULT_JTAG_KHZ)
    args = parser.parse_args()
    if args.interval <= 0 or args.seconds < 0:
        parser.error("--interval must be positive and --seconds non-negative")

    started = time.monotonic()
    jtag = None
    try:
        with open(args.log, "a", buffering=1) as log:
            while args.seconds == 0 or time.monotonic() - started < args.seconds:
                try:
                    if jtag is None:
                        jtag = connect(args.khz)
                    line, jtag = snapshot(jtag)
                    print(line, flush=True)
                    log.write(line + "\n")
                except Exception as exc:
                    line = "%s JTAG_ERROR %s" % (
                        datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                        exc,
                    )
                    print(line, flush=True)
                    log.write(line + "\n")
                    if jtag is not None:
                        try:
                            jtag.close()
                        except Exception:
                            pass
                        jtag = None
                time.sleep(args.interval)
    except KeyboardInterrupt:
        print("stopped", flush=True)
    finally:
        if jtag is not None:
            jtag.close()


if __name__ == "__main__":
    main()
