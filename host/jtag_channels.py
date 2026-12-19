#!/usr/bin/env python3
"""ER2 channel map for the i2s_spdif diagnostic build.

Single source of truth for channel indices, signatures and decoders,
matching the channel packing in rtl/spdif_debug.v:

    ch0 = {A5, spdif_mismatch[7:0], spdif_unlock[7:0],
           spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}
    ch1 = {5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}
    ch2 = {C2, spdif_min[3:0], spdif_max[3:0], spdif_anomaly[15:0]}
    ch3 = {C3, b1_min[3:0], b1_max[3:0], b1_anomaly[15:0]}
    ch4 = {C4, spdif_last_bad[7:0], b1_last_bad[7:0],
           spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}
    ch5 = {16'hC5, 4'h0, peq_clip[3:0], 1'b0, spdif_pre[2:0], 4'h0}
    ch6 = {D2, spdif_sample[23:8], lock, ever_det, valid_cnt[3:0], 2'b00}
    ch7 = {E5, tx_exp_sync[15:0], 8'h00}
    ch8 = {F1, fifo_level_min[11:0], fifo_level_max[11:0]}
    ch9 = {F2, 4'h0, fifo_level[11:0], 8'h00}
    ch10 = {F3, wr_gap_sat[7:0], wr_gap_max[15:0]}
    ch11 = {F4, peq_clip_cnt[23:0]}
    ch12 = {F5, clk_edges[23:0]}        (ref_stability_mon; NOT in the
    ch13 = {F6, clk_gates[7:0], spread[15:0]}  current top-level build)

decode(channel, value) returns the decoded dict, or None when the value
is None or the signature does not match (failed read, stale data, or a
channel the build does not instantiate).
"""

SIGNATURES = {
    0: (0xA5, 24),
    1: (0x5A, 24),
    2: (0xC2, 24),
    3: (0xC3, 24),
    4: (0xC4, 24),
    5: (0x00C5, 16),
    6: (0xD2, 24),
    7: (0xE5, 24),
    8: (0xF1, 24),
    9: (0xF2, 24),
    10: (0xF3, 24),
    11: (0xF4, 24),
    12: (0xF7, 24),   # Fs detection (P3-1): {detected, bank, period}.
                      # ref_stability_mon (0xF5/0xF6) is not in this build;
                      # if it returns it must take other indices.
    13: (0xF8, 24),   # test-tone sweep (MEASURE builds): {freq_idx, peak[23:8]}
}


def decode_ch0(v):
    return {
        "raw": v,
        "mismatch": (v >> 16) & 0xFF,
        "unlock": (v >> 8) & 0xFF,
        "spdif_bad": (v >> 4) & 0xF,
        "b1_bad": v & 0xF,
    }


def decode_ch1(v):
    return {
        "raw": v,
        "in_clip": (v >> 16) & 0xF,
        "out_clip": (v >> 12) & 0xF,
        "wr_drop": (v >> 8) & 0xF,
        "rd_und": (v >> 4) & 0xF,
        "in_jump": v & 0xF,
    }


def decode_ch2(v):
    """ch2: {C2, spdif_min[3:0], spdif_max[3:0], spdif_anomaly[15:0]}."""
    return {"raw": v, "min": (v >> 20) & 0xF, "max": (v >> 16) & 0xF,
            "cnt": v & 0xFFFF}


def decode_ch3(v):
    """ch3: {C3, b1_min[3:0], b1_max[3:0], b1_anomaly[15:0]}."""
    return {"raw": v, "min": (v >> 20) & 0xF, "max": (v >> 16) & 0xF,
            "cnt": v & 0xFFFF}


def decode_ch4(v):
    return {
        "raw": v,
        "spdif_last": (v >> 16) & 0xFF,
        "b1_last": (v >> 8) & 0xFF,
        "spdif_bad": (v >> 4) & 0xF,
        "b1_bad": v & 0xF,
    }


def decode_ch5(v):
    return {
        "raw": v,
        "peq_clip": (v >> 8) & 0xF,
        "pre": (v >> 4) & 0x7,
    }


def decode_ch6(v):
    return {
        "raw": v,
        "sample": (v >> 8) & 0xFFFF,
        "lock": (v >> 7) & 1,
        "ever_det": (v >> 6) & 1,
        "valid_cnt": (v >> 2) & 0xF,
    }


def decode_ch7(v):
    return {"raw": v, "tx_exp_sync": (v >> 8) & 0xFFFF}


def decode_ch8(v):
    return {"raw": v, "min": (v >> 12) & 0xFFF, "max": v & 0xFFF}


def decode_ch9(v):
    return {"raw": v, "level": (v >> 8) & 0xFFF}


def decode_ch10(v):
    return {"raw": v, "gap_cnt": (v >> 16) & 0xFF, "gap_max": v & 0xFFFF}


def decode_ch11(v):
    return {"raw": v, "clip_cnt": v & 0xFFFFFF}


def decode_ch12(v):
    # {F7, detected, bank, LRCK period in CLK25 cycles[19:0], 2'b00}
    period = (v >> 2) & 0xFFFFF
    fs = 25_000_000 / period if period else 0.0
    return {"raw": v, "detected": (v >> 23) & 1, "bank": (v >> 22) & 1,
            "period": period, "fs_hz": round(fs, 1)}


def decode_ch13(v):
    # MEASURE builds: {F8, freq_idx[5:0], 2'b00, peak[23:8]} (test-tone sweep
    # peak, peq_response.py).  Normal builds reuse ch13 for the PEQ loader
    # dbg window (same F8 tag, different payload) -- this decoder will
    # MISREAD it; only run sweep measurements against MEASURE=1 bitstreams.
    return {"raw": v, "freq_idx": (v >> 18) & 0x3F,
            "peak24": ((v & 0xFFFF) << 8) | 0x80}


def decode_ch14(v):
    # {F7, detected, bank, LRCK period in CLK25 cycles[19:0], 2'b00}
    fs = 25_000_000 / ((v >> 2) & 0xFFFFF) if ((v >> 2) & 0xFFFFF) else 0.0
    return {"raw": v, "detected": (v >> 23) & 1, "bank": (v >> 22) & 1,
            "period": (v >> 2) & 0xFFFFF, "fs_hz": round(fs, 1)}


_DECODERS = {
    0: decode_ch0,
    1: decode_ch1,
    2: decode_ch2,
    3: decode_ch3,
    4: decode_ch4,
    5: decode_ch5,
    6: decode_ch6,
    7: decode_ch7,
    8: decode_ch8,
    9: decode_ch9,
    10: decode_ch10,
    11: decode_ch11,
    12: decode_ch12,
    13: decode_ch13,
    14: decode_ch14,
}


# (tag, shift) per channel, for tag-only identification of a raw ER1 word
# without picking a decoder (auto-rotate burst reads arrive unaligned).
CHANNEL_TAGS = {ch: SIGNATURES[ch] for ch in SIGNATURES}


def decode(channel, value):
    """Decode an ER1 word for `channel`; None if value is None or the
    signature does not match."""
    if value is None:
        return None
    sig, shift = SIGNATURES[channel]
    if (value >> shift) != sig:
        return None
    return _DECODERS[channel](value)
