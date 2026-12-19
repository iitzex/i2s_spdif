#!/usr/bin/env python3
"""Continuously log FIFO waterline and audio error counters over JTAGG.

Channel layout lives in jtag_channels.py (matches rtl/spdif_debug.v).
ch12/ch13 (ref_stability_mon MCLK telemetry) are optional: they only
exist in builds that instantiate ref_stability_mon. On the first
signature mismatch they are marked absent for the session, the clk_*
fields are omitted from the log line, and no reconnect is attempted --
only transport errors reconnect.
"""
import argparse
import datetime
import time

from jtag_channels import SIGNATURES, decode
from jtag_common import DEFAULT_JTAG_KHZ, open_jtag, read32

# Scratch for the per-poll delta of the free-running PEQ clip counter.
_prev_clip = {"v": None}

# Must match ref_stability_mon.v: gate = 2^24 CLK25 cycles, CLK25 = 25 MHz.
GATE_CYCLES = 1 << 24
REF_HZ = 25_000_000
NOM_MCLK_HZ = 22_579_200  # 512 * 44.1 kHz

CORE_CHANNELS = (0, 1, 3, 5, 8, 9, 10, 11)
OPTIONAL_CHANNELS = (12, 13)  # ref_stability_mon; absent in the 12ch build


def read_decoded(jtag, channel):
    """read32 + signature decode; None value or bad signature -> (None, jtag)."""
    value, jtag = read32(jtag, channel)
    if value is None:
        raise RuntimeError("JTAG read failed on channel %d" % channel)
    d = decode(channel, value)
    if d is None:
        # Signature mismatch: channel not in this build OR its source clock
        # is stopped (e.g. ch10 packs a BCLK-domain cdc_snapshot; with no
        # I2S source BCLK never ticks and even the tag reads 0).  Treat as
        # absent, not a transport error -- the poll loop must keep running.
        return None, jtag
    return d, jtag


def connect(khz):
    # open_jtag(): idcode print + fast-path probe; Ecp5Jtag.__init__ already
    # does a TAP reset, so the TAP is in Run-Test/Idle afterwards.
    return open_jtag(khz=khz)


def snapshot(jtag, optional_ok):
    values = {}
    for channel in CORE_CHANNELS:
        d, jtag = read_decoded(jtag, channel)
        if d is None:
            if optional_ok.get(channel, True):
                print("note: ch%d not decodable (absent or source clock "
                      "stopped); omitted" % channel, flush=True)
            optional_ok[channel] = False
        else:
            optional_ok[channel] = True
            values[channel] = d

    # Optional channels: absent in builds without ref_stability_mon. A
    # signature mismatch means "not in this build", NOT a transport error.
    for channel in OPTIONAL_CHANNELS:
        if not optional_ok.get(channel, True):
            continue
        value, jtag = read32(jtag, channel)
        d = decode(channel, value)
        if d is None:
            optional_ok[channel] = False
            print("note: ch%d (signature %04X) not present in this build; "
                  "clk_* fields omitted" % (channel, SIGNATURES[channel][0]),
                  flush=True)
        else:
            values[channel] = d

    missing = [ch for ch in CORE_CHANNELS if ch not in values]
    if missing:
        # No-source / partial state: report it and skip the counter line
        # instead of KeyError-ing (fixed 2026-12-19).
        return ("%s state=NOSOURCE ch_absent=%s"
                % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                   missing), jtag)

    ch0 = values[0]
    ch1 = values[1]
    ch3 = values[3]
    ch5 = values[5]
    ch8 = values[8]
    ch9 = values[9]
    ch10 = values[10]
    ch11 = values[11]
    level = ch9["level"]
    low, high = ch8["min"], ch8["max"]
    gap_cnt, gap_max = ch10["gap_cnt"], ch10["gap_max"]
    bclk_iv_max = ch3["max"]

    # Free-running PEQ clip counter: raw value + per-poll delta.  A nonzero
    # delta means the PEQ is clipping *right now*, unlike the sticky 4-bit
    # peq_clip which saturates at 15.
    clip_raw = ch11["clip_cnt"]
    prev_clip = _prev_clip["v"]
    if prev_clip is None:
        clip_now = 0
    else:
        clip_now = (clip_raw - prev_clip) & 0xFFFFFF
        if clip_now > 1000000:      # counter reset (FPGA reconfigured)
            clip_now = 0
    _prev_clip["v"] = clip_raw

    if level == 0:
        state = "EMPTY"
    elif abs(level - 1024) <= 16:
        state = "MIDPOINT"
    elif level < 1024:
        state = "LOW/REFILL"
    else:
        state = "HIGH"

    line = ("%s state=%s fifo=%d min=%d max=%d "
            "wr_drop=%d rd_und=%d in_clip=%d out_clip=%d in_jump=%d "
            "peq_clip=%d spdif_mismatch=%d spdif_unlock=%d bclk_bad=%d "
            "wr_gap_cnt=%d wr_gap_max=%d bclk_iv_max=%d "
            "peq_clip_now=%d peq_clip24=%d"
            % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
               state,
               level,
               low,
               high,
               ch1["wr_drop"],
               ch1["rd_und"],
               ch1["in_clip"],
               ch1["out_clip"],
               ch1["in_jump"],
               ch5["peq_clip"],
               ch0["mismatch"],
               ch0["unlock"],
               ch3["cnt"],
               gap_cnt,
               gap_max,
               bclk_iv_max,
               clip_now,
               clip_raw))

    # Optional ch12/ch13 telemetry: gate on FIELD presence, not channel
    # presence.  Builds before P3-1 packed ref_stability_mon here (F5/F6,
    # "edges"/"gates"); current builds pack fs_detect (F7) / MEASURE tone
    # (F8) at the same indices, which decode fine but have different keys.
    # A bare channel check caused KeyError('edges') every poll (fixed
    # 2026-12-19); now the clk_* fields are only printed when both exist,
    # and an fs_detect ch12 is reported as fs_hz/bank instead.
    if 12 in values and 13 in values and "edges" in values[12] \
            and "gates" in values[13]:
        # Source MCLK frequency/stability vs the independent 25 MHz
        # oscillator. Absolute ppm is relative to CLK25's own (unnominal)
        # 25 MHz.
        clk_edges = values[12]["edges"]
        clk_gate_cnt = values[13]["gates"]
        clk_spread = values[13]["spread"]
        if clk_edges:
            clk_mhz = REF_HZ * clk_edges / GATE_CYCLES / 1e6
            clk_ppm = (clk_mhz * 1e6 - NOM_MCLK_HZ) / NOM_MCLK_HZ * 1e6
            clk_spread_ppm = clk_spread / clk_edges * 1e6
        else:
            clk_mhz = clk_ppm = clk_spread_ppm = 0.0
        line += (" clk_edges=%d clk_mhz=%.3f clk_ppm=%.1f "
                 "clk_spread=%d clk_spread_ppm=%.1f clk_gates=%d"
                 % (clk_edges, clk_mhz, clk_ppm,
                    clk_spread, clk_spread_ppm, clk_gate_cnt))
    elif 12 in values and "fs_hz" in values[12]:
        line += (" fs_hz=%s bank=%d det=%d"
                 % (values[12]["fs_hz"], values[12]["bank"],
                    values[12]["detected"]))

    return line, jtag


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
    optional_ok = {}
    try:
        with open(args.log, "a", buffering=1) as log:
            while args.seconds == 0 or time.monotonic() - started < args.seconds:
                try:
                    if jtag is None:
                        jtag = connect(args.khz)
                    line, jtag = snapshot(jtag, optional_ok)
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
