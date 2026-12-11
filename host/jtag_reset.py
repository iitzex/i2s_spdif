#!/usr/bin/env python3
"""ECP5 soft reset over JTAG: LSC_REFRESH (IR = 0x79).

Equivalent to toggling the PROGRAMN pin or power-cycling: the fabric
reconfigures from the SPI flash image.  Only a handful of IR/DR bits move,
so this survives cables/ports where bulk SRAM or flash programming fails
(measured 2026-12-11: Refresh succeeded while every bulk transfer CRC'd out).

After the reset the script re-probes an ER1 channel to prove the fabric is
running the flash bitstream again (signature check via jtag_channels).
"""
import argparse
import sys
import time

from jtag_common import _access, open_jtag, read32, recover
from jtag_channels import SIGNATURES, decode

IR_REFRESH = 0x79   # LSC_REFRESH, ECP5 sysCONFIG User Guide (FPGA-TN-02039)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--channel", type=int, default=5,
                    help="ER1 channel used to verify the fabric (default 5)")
    ap.add_argument("--wait", type=float, default=0.5,
                    help="reconfiguration settle time in seconds")
    ap.add_argument("--khz", type=int, default=None, help="TCK frequency in kHz")
    args = ap.parse_args()

    e = open_jtag(khz=args.khz)
    print("issuing REFRESH (IR 0x79) ...", flush=True)
    _access(e, IR_REFRESH, 8, 0)          # REFRESH executes at Update-IR
    time.sleep(args.wait)

    # Reconfig restarts the fabric; bring the TAP back to a known state
    # (TAP reset clears the FPGA-side channel register / auto-rotate).
    e = recover(e)

    ok = False
    for attempt in range(3):
        try:
            # read32 returns (value, jtag_object); signature = (tag, shift)
            v = read32(e, args.channel)[0]
            exp_sig, exp_shift = SIGNATURES[args.channel]
            sig = v >> exp_shift
            print(f"ch{args.channel} sig={sig:04x} (expect {exp_sig:04x}) ->",
                  decode(args.channel, v))
            if sig == exp_sig:
                ok = True
                break
        except Exception as exc:
            print(f"ch{args.channel} attempt {attempt}: {exc}")
        time.sleep(0.3)

    if ok:
        print("RESULT: PASS fabric reconfigured from flash and running")
        return 0
    print("RESULT: FAIL fabric not responding after REFRESH")
    return 1


if __name__ == "__main__":
    sys.exit(main())
