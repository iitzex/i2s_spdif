`default_nettype none
// Observation-only debug block for the Colorlight i5 board design.
// ----------------------------------------------------------------------------
// Every counter in this module lives in the mclk clock domain (22.4 MHz).
// Signals produced in other clock domains are synchronized with sync_2ff
// before they are packed into a JTAG channel, so a 32-bit probe word never
// mixes fields sampled at different instants of the jtck domain.
//
// Channel layout is kept identical to the previous top-level implementation:
//   ch0 = {A5, spdif_mismatch, spdif_unlock, jitter_bad_stat[7:0]}
//   ch1 = {5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}
//   ch2 = spdif_out BMC edge-interval statistics
//   ch3 = b1 BCLK edge-interval statistics
//   ch4 = combined bad-interval statistics
//   ch5 = {16'hC5, 4'h0, peq_clip[3:0], 1'b0, spdif_pre[2:0], 4'h0}  (PEQ clip + preamble; probe_ch5)
//   ch6 = {D2, spdif_sample[23:8], lock, ever_det, valid_cnt[3:0], 00}
//   ch7 = {E5, tx_exp_sync, 00} (encoder packed payload)
//   ch8 = {F1, fifo_level_min[11:0], fifo_level_max[11:0]}
//   ch9 = {F2, 4'h0, fifo_level[11:0], 8'h00}
//   ch10 = {F3, wr_gap_sat[7:0], wr_gap_max[15:0]}  (source write-gap)
//   ch11 = {F4, peq_clip_cnt[23:0]}  (free-running PEQ clip events)
//
// No audio-path signal is modified here: sig_spdif is the net BEFORE the spdif_out
// IOFF. Feeding the IOFF Q back into fabric would prevent IOLOGIC packing.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spdif_debug (
    input  wire       mclk,             // 22.4 MHz reference clock
    input  wire       reset_e2_n,     // mclk-domain reset


    input  wire       sig_spdif,        // spdif_out before the spdif_out IOFF retime (pre-IOFF net)
    input  wire       sig_b1,         // external BCLK
    input  wire       core_clk,       // core_clk source domain (dbg_core/packed/peq_clip)
    input  wire [15:0] dbg_packed_sample, // core_clk domain, ~stable per subframe
    input  wire [31:0] dbg_bclk,      // bclk-domain diagnostics
    input  wire [31:0] dbg_gap,       // bclk-domain write-gap diagnostics
    input  wire [7:0]  dbg_core,      // core_clk-domain diagnostics
    input  wire [3:0]  dbg_peq_clip,  // core_clk-domain PEQ saturation
    input  wire [23:0] dbg_peq_clip_cnt, // core_clk-domain free-running clip events
    input  wire [11:0] dbg_fifo_level,// core_clk-domain FIFO occupancy
    input  wire [11:0] dbg_fifo_min,  // core_clk-domain FIFO level min
    input  wire [11:0] dbg_fifo_max,  // core_clk-domain FIFO level max
    input  wire        clk25,         // board 25 MHz reference (fs_detect domain)
    input  wire [21:0] dbg_fs,        // clk25 domain: {detected, bank, period[19:0]}
    input  wire [31:0] dbg_tone,      // core_clk: {2'b00, freq_idx, peak[23:0]}
    output wire [14*32-1:0] probes
);

// ---- external-label diagnostics, synchronized into mclk ------------------
/* verilator lint_off UNUSEDSIGNAL */
wire [31:0] dbg_bclk_sync;  // only [11:0] packed (clip/drop/jump); tag/peak not carried
/* verilator lint_on UNUSEDSIGNAL */
wire [31:0] dbg_gap_sync;
wire [7:0]  dbg_core_sync;
wire [3:0]  dbg_peq_clip_sync;
wire [23:0] dbg_peq_clip_cnt_sync;
wire [15:0] tx_exp_sync;
wire [11:0] dbg_fifo_level_sync;
wire [11:0] dbg_fifo_min_sync;
wire [11:0] dbg_fifo_max_sync;

// P2-1 atomic snapshot-CDC instead of independent per-bit sync_2ff.
// dbg_bclk source = external BCLK; dbg_core/peq_clip/packed source = core_clk.
cdc_snapshot #(.WIDTH(32)) u_sync_bclk (
    .src_clk(sig_b1), .src_rst_n(reset_e2_n), .din(dbg_bclk),
    .dst_clk(mclk),   .dst_rst_n(reset_e2_n), .dout(dbg_bclk_sync)
);
cdc_snapshot #(.WIDTH(32)) u_sync_gap (
    .src_clk(sig_b1), .src_rst_n(reset_e2_n), .din(dbg_gap),
    .dst_clk(mclk),   .dst_rst_n(reset_e2_n), .dout(dbg_gap_sync)
);
cdc_snapshot #(.WIDTH(8)) u_sync_core (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_core),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_core_sync)
);
cdc_snapshot #(.WIDTH(4)) u_sync_peq_clip (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_peq_clip),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_peq_clip_sync)
);
cdc_snapshot #(.WIDTH(24)) u_sync_peq_clip_cnt (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_peq_clip_cnt),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_peq_clip_cnt_sync)
);
cdc_snapshot #(.WIDTH(16)) u_sync_packed (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_packed_sample),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(tx_exp_sync)
);
// P2-1 snapshot-CDC for multi-bit FIFO level telemetry (core_clk -> mclk).
cdc_snapshot #(.WIDTH(12)) u_sync_fifo_level (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_level),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_level_sync)
);
cdc_snapshot #(.WIDTH(12)) u_sync_fifo_min (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_min),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_min_sync)
);
cdc_snapshot #(.WIDTH(12)) u_sync_fifo_max (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_max),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_max_sync)
);

// ---- spdif_out payload integrity ---------------------------------------------
// Legal BMC edge intervals can coexist with a wrong decoded audio word.
// Compare the decoded net feeding the IOFF with the payload spdif_tx
// actually packed. tx_exp_sync is settled well before spdif_valid asserts.
// Count only after lock: the decoder can emit one false-preamble sample
// during startup, and the saturating counter is not cleared until POR.
/* verilator lint_off UNUSEDSIGNAL */
wire [23:0] spdif_sample;     // only [23:8] compared; low byte is AUX padding
/* verilator lint_on UNUSEDSIGNAL */
wire        spdif_valid;
/* verilator lint_off UNUSEDSIGNAL */
wire [2:0]  spdif_pre;        // decoded but not packed into a JTAG channel; kept for probing
/* verilator lint_on UNUSEDSIGNAL */
wire        spdif_lock;

spdif_rx_probe u_rx_spdif (
    .clk(mclk), .reset_n(reset_e2_n), .din(sig_spdif),
    .sample(spdif_sample), .valid(spdif_valid),
    .pre(spdif_pre), .lock(spdif_lock)
);

reg [7:0]  spdif_mismatch;
reg [7:0]  spdif_unlock;
reg        spdif_lock_q;

always @(posedge mclk) begin
    if (!reset_e2_n) begin
        spdif_mismatch <= 8'd0;
        spdif_unlock   <= 8'd0;
        spdif_lock_q   <= 1'b0;
    end else if (spdif_valid) begin
        if (spdif_lock &&
            (spdif_sample[23:8] != tx_exp_sync) && (spdif_mismatch != 8'hFF))
            spdif_mismatch <= spdif_mismatch + 8'd1;
        // Only count a real lock loss after the decoder has locked once.
        // This must stay outside the spdif_lock gate above.
        if (spdif_lock_q && !spdif_lock && (spdif_unlock != 8'hFF))
            spdif_unlock <= spdif_unlock + 8'd1;
        spdif_lock_q <= spdif_lock;
    end
end

// ---- edge-interval observation (resolution: one mclk cycle) --------------
wire [31:0] spdif_jitter_stat;
wire [31:0] b1_jitter_stat;
wire [31:0] jitter_bad_stat;

jitter_mon u_jitter_mon (
    .ref_clk(mclk),
    .ref_rst_n(reset_e2_n),
    .sig_spdif(sig_spdif),
    .sig_b1(sig_b1),
    .spdif_stat(spdif_jitter_stat),
    .b1_stat(b1_jitter_stat),
    .bad_stat(jitter_bad_stat)
);

// ---- channel packing (bit layout must stay stable) ---------------------
wire [31:0] probe_ch0 = {8'hA5, spdif_mismatch, spdif_unlock,
                         jitter_bad_stat[7:0]};
wire [31:0] probe_ch1 = {8'h5A, 4'b0000,
                         dbg_bclk_sync[11:8],   // in_clip
                         dbg_core_sync[7:4],    // out_clip
                         dbg_bclk_sync[7:4],    // wr_drop
                         dbg_core_sync[3:0],    // rd_und
                         dbg_bclk_sync[3:0]};   // in_jump
wire [31:0] probe_ch2 = spdif_jitter_stat;
wire [31:0] probe_ch3 = b1_jitter_stat;
wire [31:0] probe_ch4 = jitter_bad_stat;
wire [31:0] probe_ch5 = {16'hC5, 4'h0, dbg_peq_clip_sync, 1'b0, spdif_pre, 4'h0}; // PEQ clip + decoded preamble Z/X/Y
// ch6 = {8'hD2, spdif_sample[23:8], spdif_lock, ever_det, spdif_valid_cnt[3:0], 2'b00}:
// audio word demodulated from the actual D20 (SPDIF_OUT) pad by the independent
// spdif_rx_probe decoder, plus decoder health: spdif_lock, a sticky
// "at least one subframe decoded since POR" flag, and a free-running count of
// decoded subframes. A live stream must show ever_det=1 and valid_cnt ticking.
wire        ever_det;
reg  [3:0]  spdif_valid_cnt;

/* verilator lint_off PROCASSINIT */
reg         ever_det_r = 1'b0;
/* verilator lint_on PROCASSINIT */

assign ever_det = ever_det_r;
always @(posedge mclk) begin
    if (spdif_valid) begin
        ever_det_r    <= 1'b1;
        spdif_valid_cnt <= spdif_valid_cnt + 4'd1;
    end
end
wire [31:0] probe_ch6 = {8'hD2, spdif_sample[23:8], spdif_lock, ever_det,
                         spdif_valid_cnt, 2'b00};
// ch7 = {8'hE5, tx_exp_sync, 8'h00}: the payload spdif_tx actually packed
// (CDC'd dbg_packed_sample). Compare against ch6: equal => the pad carries
// exactly the encoded audio.
wire [31:0] probe_ch7 = {8'hE5, tx_exp_sync, 8'h00};
// P2-2 FIFO level telemetry (P2-1 snapshot-CDC)
wire [31:0] probe_ch8 = {8'hF1, dbg_fifo_min_sync, dbg_fifo_max_sync}; // min/max
wire [31:0] probe_ch9 = {8'hF2, 4'h0, dbg_fifo_level_sync, 8'h00};    // level
wire [31:0] probe_ch10 = dbg_gap_sync;                                 // {F3, gap_sat, gap_max}
wire [31:0] probe_ch11 = {8'hF4, dbg_peq_clip_cnt_sync};               // {F4, peq_clip_cnt[23:0]}

// ch12 (Fs detection, P3-1): {F7, detected, bank, LRCK period in CLK25
// cycles[19:0], 2'b00}.  Synchronized from the clk25 domain with its own
// snapshot CDC (src side has a clk25-domain POR here; dbg_fs changes only
// once per LRCK period, so snapshot tearing is impossible by construction).
/* verilator lint_off PROCASSINIT */
reg [7:0] por25 = 8'd0;
/* verilator lint_on PROCASSINIT */
always @(posedge clk25) begin
    if (!(&por25))
        por25 <= por25 + 8'd1;
end
wire [21:0] dbg_fs_sync;
cdc_snapshot #(.WIDTH(22)) u_sync_fs (
    .src_clk(clk25),    .src_rst_n(&por25),   .din(dbg_fs),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fs_sync)
);
wire [31:0] probe_ch12 = {8'hF7, dbg_fs_sync[21:20], dbg_fs_sync[19:0], 2'b00};

// ch13 (test-tone sweep, MEASURE builds): {F8, freq_idx[5:0], 2'b00,
// peak[23:8]}.  In normal builds dbg_tone is tied 0 -> the F8 signature
// never matches and the host marks the channel absent.
/* verilator lint_off UNUSEDSIGNAL */
wire [31:0] dbg_tone_sync;   // [31:30]/[7:0] are padding by design
/* verilator lint_on UNUSEDSIGNAL */
cdc_snapshot #(.WIDTH(32)) u_sync_tone (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_tone),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_tone_sync)
);
wire [31:0] probe_ch13 = {8'hF8, dbg_tone_sync[29:24], 2'b00, dbg_tone_sync[23:8]};

assign probes = {
    probe_ch13,
    probe_ch12,
    probe_ch11,
    probe_ch10,
    probe_ch9, probe_ch8, probe_ch7, probe_ch6, probe_ch5, probe_ch4,
    probe_ch3, probe_ch2, probe_ch1, probe_ch0
};

endmodule
