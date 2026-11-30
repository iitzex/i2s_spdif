#!/usr/bin/env python3
"""Long-run JTAGG hunt for intermittent S/PDIF crackling.

Reads ch0, which is the ER1 default after a TAP reset (other channels can be
selected with e.select_channel(n) once ER2 readback has been verified).

    ch0 = {A5, d20_mismatch[7:0], d20_unlock[7:0],
           d20_bad_cnt[3:0], b1_bad_cnt[3:0]}

d20_mismatch counts decoded d20 payloads that differ from the word spdif_tx
actually packed; d20_unlock counts losses of decoder lock after it locked.
d20_bad_cnt / b1_bad_cnt count out-of-range edge intervals, latched so a slow
poll can still see one-shot events.

Usage:
    python3 jtag_anomaly_hunt.py --seconds 1800 --log /tmp/i2s_hunt.log
"""

import argparse
import datetime
import sys
import time

sys.path.insert(0, '/Users/qn/Code/ecp5/looptest')
from dirtyjtag import Ecp5Jtag


def rd(e):
    return e.read_er1(bits=32)


def dec(v):
    if ((v >> 24) & 0xFF) != 0xA5:
        return None
    return {
        'mismatch': (v >> 16) & 0xFF,
        'unlock':   (v >> 8) & 0xFF,
        'd20_bad':  (v >> 4) & 0xF,
        'b1_bad':   v & 0xF,
    }


def now():
    return datetime.datetime.now().strftime('%H:%M:%S')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=1800.0)
    ap.add_argument('--interval', type=float, default=1.0)
    ap.add_argument('--log', default='/tmp/i2s_anomaly_hunt.log')
    args = ap.parse_args()

    e = Ecp5Jtag(khz=6000)
    print('idcode', hex(e.idcode()), flush=True)

    first = dec(rd(e))
    if first is None:
        raise SystemExit('ch0 signature error: %08X' % rd(e))
    base = dict(first)
    print('baseline', base, flush=True)

    log = open(args.log, 'w')
    log.write('baseline %r\n' % base)
    t0 = time.time()
    last_heartbeat = 0.0
    events = 0
    bad_sig = 0
    n = 0

    while time.time() - t0 < args.seconds:
        v = rd(e)
        d = dec(v)
        n += 1
        if d is None:
            bad_sig += 1
            line = '%s BAD_SIG raw=%08X' % (now(), v)
        else:
            changed = any(d[k] != base[k] for k in d)
            if changed:
                events += 1
                line = ('%s EVENT mismatch=%d unlock=%d d20_bad=%d b1_bad=%d' %
                        (now(), d['mismatch'], d['unlock'],
                         d['d20_bad'], d['b1_bad']))
                base = dict(d)
            else:
                elapsed = time.time() - t0
                if elapsed - last_heartbeat >= 10.0:
                    line = ('%s quiet mismatch=%d unlock=%d d20_bad=%d b1_bad=%d' %
                            (now(), d['mismatch'], d['unlock'],
                             d['d20_bad'], d['b1_bad']))
                    last_heartbeat = elapsed
                else:
                    time.sleep(args.interval)
                    continue
        print(line, flush=True)
        log.write(line + '\n')
        log.flush()
        time.sleep(args.interval)

    summary = [
        'elapsed=%.1fs reads=%d bad_sig=%d events=%d' %
        (time.time() - t0, n, bad_sig, events),
        'RESULT %s' % ('no anomaly during run' if events == 0 and bad_sig == 0
                       else 'anomaly events recorded (see log)'),
    ]
    for s in summary:
        print(s, flush=True)
        log.write(s + '\n')
    log.close()
    e.close()


if __name__ == '__main__':
    main()
