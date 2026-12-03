// Observation-only debug block for the Colorlight i5 board design.
// ----------------------------------------------------------------------------
// Every counter in this module lives in the mclk clock domain (22.4 MHz).
// Signals produced in other clock domains are synchronized with sync_2ff
// before they are packed into a JTAG channel, so a 32-bit probe word never
// mixes fields sampled at different instants of the jtck domain.
//
// Channel layout is kept identical to the previous top-level implementation:
//   ch0 = {A5, d20_mismatch, d20_unlock, jitter_bad_stat[7:0]}
//   ch1 = {5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}
//   ch2 = d20 BMC edge-interval statistics
//   ch3 = b1 BCLK edge-interval statistics
//   ch4 = combined bad-interval statistics
//   ch5 = {d20_anomaly, b1_anomaly}
//   ch6 = 0x5A5A5A5A, ch7 = 0xA5A5A5A5 (signatures)
//
// No audio-path signal is modified here: sig_d20 is the net BEFORE the d20
// IOFF. Feeding the IOFF Q back into fabric would prevent IOLOGIC packing.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spdif_debug (
    input  wire       mclk,             // 22.4 MHz reference clock
    input  wire       reset_e2_n,     // mclk-domain reset

    input  wire       sig_d20,        // spdif_out before the d20 IOFF
    input  wire       sig_b1,         // external BCLK
    input  wire       core_clk,       // core_clk source domain (dbg_core/packed/peq_clip)
    input  wire [15:0] dbg_packed_sample, // core_clk domain, ~stable per subframe
    input  wire [31:0] dbg_bclk,      // bclk-domain diagnostics
    input  wire [7:0]  dbg_core,      // core_clk-domain diagnostics
    input  wire [3:0]  dbg_peq_clip,  // core_clk-domain PEQ saturation
    input  wire [10:0] dbg_fifo_level,// core_clk-domain FIFO occupancy
    input  wire [10:0] dbg_fifo_min,  // core_clk-domain FIFO level min
    input  wire [10:0] dbg_fifo_max,  // core_clk-domain FIFO level max
    output wire [10*32-1:0] probes
);

// ---- external-label diagnostics, synchronized into mclk ------------------
/* verilator lint_off UNUSEDSIGNAL */
wire [31:0] dbg_bclk_sync;  // only [11:0] packed (clip/drop/jump); tag/peak not carried
/* verilator lint_on UNUSEDSIGNAL */
wire [7:0]  dbg_core_sync;
wire [3:0]  dbg_peq_clip_sync;
wire [15:0] tx_exp_sync;
wire [10:0] dbg_fifo_level_sync;
wire [10:0] dbg_fifo_min_sync;
wire [10:0] dbg_fifo_max_sync;

// P2-1 atomic snapshot-CDC instead of independent per-bit sync_2ff.
// dbg_bclk source = external BCLK; dbg_core/peq_clip/packed source = core_clk.
cdc_snapshot #(.WIDTH(32)) u_sync_bclk (
    .src_clk(sig_b1), .src_rst_n(reset_e2_n), .din(dbg_bclk),
    .dst_clk(mclk),   .dst_rst_n(reset_e2_n), .dout(dbg_bclk_sync)
);
cdc_snapshot #(.WIDTH(8)) u_sync_core (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_core),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_core_sync)
);
cdc_snapshot #(.WIDTH(4)) u_sync_peq_clip (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_peq_clip),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_peq_clip_sync)
);
cdc_snapshot #(.WIDTH(16)) u_sync_packed (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_packed_sample),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(tx_exp_sync)
);
// P2-1 snapshot-CDC for multi-bit FIFO level telemetry (core_clk -> mclk).
cdc_snapshot #(.WIDTH(11)) u_sync_fifo_level (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_level),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_level_sync)
);
cdc_snapshot #(.WIDTH(11)) u_sync_fifo_min (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_min),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_min_sync)
);
cdc_snapshot #(.WIDTH(11)) u_sync_fifo_max (
    .src_clk(core_clk), .src_rst_n(reset_e2_n), .din(dbg_fifo_max),
    .dst_clk(mclk),     .dst_rst_n(reset_e2_n), .dout(dbg_fifo_max_sync)
);

// ---- d20 payload integrity ---------------------------------------------
// Legal BMC edge intervals can coexist with a wrong decoded audio word.
// Compare the decoded net feeding the IOFF with the payload spdif_tx
// actually packed. tx_exp_sync is settled well before d20_valid asserts.
// Count only after lock: the decoder can emit one false-preamble sample
// during startup, and the saturating counter is not cleared until POR.
/* verilator lint_off UNUSEDSIGNAL */
wire [23:0] d20_sample;     // only [23:8] compared; low byte is AUX padding
/* verilator lint_on UNUSEDSIGNAL */
wire        d20_valid;
/* verilator lint_off UNUSEDSIGNAL */
wire [2:0]  d20_pre;        // decoded but not packed into a JTAG channel; kept for probing
/* verilator lint_on UNUSEDSIGNAL */
wire        d20_lock;

spdif_rx_probe u_rx_d20 (
    .clk(mclk), .reset_n(reset_e2_n), .din(sig_d20),
    .sample(d20_sample), .valid(d20_valid),
    .pre(d20_pre), .lock(d20_lock)
);

reg [7:0]  d20_mismatch;
reg [7:0]  d20_unlock;
reg        d20_lock_q;

always @(posedge mclk) begin
    if (!reset_e2_n) begin
        d20_mismatch <= 8'd0;
        d20_unlock   <= 8'd0;
        d20_lock_q   <= 1'b0;
    end else if (d20_valid) begin
        if (d20_lock &&
            (d20_sample[23:8] != tx_exp_sync) && (d20_mismatch != 8'hFF))
            d20_mismatch <= d20_mismatch + 8'd1;
        // Only count a real lock loss after the decoder has locked once.
        // This must stay outside the d20_lock gate above.
        if (d20_lock_q && !d20_lock && (d20_unlock != 8'hFF))
            d20_unlock <= d20_unlock + 8'd1;
        d20_lock_q <= d20_lock;
    end
end

// ---- edge-interval observation (resolution: one mclk cycle) --------------
wire [31:0] d20_jitter_stat;
wire [31:0] b1_jitter_stat;
wire [31:0] jitter_bad_stat;

jitter_mon u_jitter_mon (
    .ref_clk(mclk),
    .ref_rst_n(reset_e2_n),
    .sig_d20(sig_d20),
    .sig_b1(sig_b1),
    .d20_stat(d20_jitter_stat),
    .b1_stat(b1_jitter_stat),
    .bad_stat(jitter_bad_stat)
);

// ---- channel packing (bit layout must stay stable) ---------------------
wire [31:0] probe_ch0 = {8'hA5, d20_mismatch, d20_unlock,
                         jitter_bad_stat[7:0]};
wire [31:0] probe_ch1 = {8'h5A, 4'b0000,
                         dbg_bclk_sync[11:8],   // in_clip
                         dbg_core_sync[7:4],    // out_clip
                         dbg_bclk_sync[7:4],    // wr_drop
                         dbg_core_sync[3:0],    // rd_und
                         dbg_bclk_sync[3:0]};   // in_jump
wire [31:0] probe_ch2 = d20_jitter_stat;
wire [31:0] probe_ch3 = b1_jitter_stat;
wire [31:0] probe_ch4 = jitter_bad_stat;
wire [31:0] probe_ch5 = {16'hC5, 4'h0, dbg_peq_clip_sync, 1'b0, d20_pre, 4'h0}; // PEQ clip + decoded preamble Z/X/Y
wire [31:0] probe_ch6 = 32'h5A5A5A5A;
wire [31:0] probe_ch7 = 32'hA5A5A5A5;
// P2-2 FIFO level telemetry (P2-1 snapshot-CDC)
wire [31:0] probe_ch8 = {8'hF1, 1'b0, dbg_fifo_min_sync[10:0], 1'b0, dbg_fifo_max_sync[10:0]}; // min/max
wire [31:0] probe_ch9 = {8'hF2, 5'h0, dbg_fifo_level_sync[10:0], 8'h00};                       // level

assign probes = {
    probe_ch9, probe_ch8, probe_ch7, probe_ch6, probe_ch5, probe_ch4,
    probe_ch3, probe_ch2, probe_ch1, probe_ch0
};

endmodule
