#!/usr/bin/env python3
"""Long-run edge-interval monitor reader via JTAGG ER1/ER2.

Reads the two observation channels added in jitter_mon.v:

    ch2 = {8'hC2, d20_min[3:0], d20_max[3:0], d20_anomaly[15:0]}
    ch3 = {8'hC3, b1_min[3:0],  b1_max[3:0],  b1_anomaly[15:0]}

Expected intervals (resolution = one e2 cycle = 44.6 ns):
    d20 both-edge : 4 / 8 / 12  (1 / 2 / 3 half-cells; 12 = Z/X/Y preamble)
    b1  rising    : 8            (BCLK = e2/8, 50% duty)

This is NOT a ps jitter meter. It latches gross interval anomalies into
saturating counters so a ~1 Hz JTAG poll can still see one-shot events.

Usage:
    python3 jtag_jitter_read.py --seconds 1800 --interval 10
"""

import argparse
import datetime
import sys
import time

sys.path.insert(0, '/Users/qn/Code/ecp5/looptest')
from dirtyjtag import Ecp5Jtag


def rd(e, ch):
    e.write_er2(0x80 | ch)
    time.sleep(0.03)
    return e.read_er1(bits=32)


def decode(v, sig):
    if ((v >> 24) & 0xFF) != sig:
        return None
    return {
        'min': (v >> 20) & 0xF,
        'max': (v >> 16) & 0xF,
        'cnt': v & 0xFFFF,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=1800.0,
                    help='total run duration (default: 1800 = 30 min)')
    ap.add_argument('--interval', type=float, default=10.0,
                    help='periodic print interval in seconds (default: 10)')
    ap.add_argument('--log', default='/tmp/i2s_jitter_monitor.log')
    args = ap.parse_args()

    e = Ecp5Jtag(khz=6000)
    print('idcode', hex(e.idcode()), flush=True)

    log = open(args.log, 'w')
    t0 = time.time()
    reads = 0
    bad2 = bad3 = 0
    last_print = 0.0
    last = {'d20': None, 'b1': None}

    while time.time() - t0 < args.seconds:
        v2 = rd(e, 2)
        v3 = rd(e, 3)
        reads += 1

        d20 = decode(v2, 0xC2)
        b1 = decode(v3, 0xC3)
        if d20 is None:
            bad2 += 1
        if b1 is None:
            bad3 += 1
        if d20 is not None and b1 is not None:
            last['d20'] = d20
            last['b1'] = b1

        now = time.time() - t0
        if now - last_print >= args.interval:
            ts = datetime.datetime.now().strftime('%H:%M:%S')
            if d20 is None or b1 is None:
                line = ('%s BAD_SIG ch2=%08X ch3=%08X' % (ts, v2, v3))
            else:
                line = ('%s d20:min=%d max=%d anomaly=%d | '
                        'b1:min=%d max=%d anomaly=%d' %
                        (ts, d20['min'], d20['max'], d20['cnt'],
                         b1['min'], b1['max'], b1['cnt']))
            print(line, flush=True)
            log.write(line + '\n')
            log.flush()
            last_print = now

    elapsed = time.time() - t0
    log.close()

    d = last['d20']
    b = last['b1']
    print('elapsed=%.1fs reads=%d bad_sig_ch2=%d bad_sig_ch3=%d' %
          (elapsed, reads, bad2, bad3))
    if d is None or b is None:
        print('RESULT INCONCLUSIVE (no valid final sample)')
    elif d['cnt'] == 0 and b['cnt'] == 0 and bad2 == 0 and bad3 == 0:
        print('RESULT PASS: no interval anomaly in %.1fs' % elapsed)
    else:
        print('RESULT ANOMALY: d20_anomaly=%d b1_anomaly=%d '
              '(see %s)' % (d['cnt'], b['cnt'], args.log))

    if d is not None:
        print('final d20: min=%d max=%d anomaly=%d' %
              (d['min'], d['max'], d['cnt']))
    if b is not None:
        print('final b1 : min=%d max=%d anomaly=%d' %
              (b['min'], b['max'], b['cnt']))


if __name__ == '__main__':
    main()
