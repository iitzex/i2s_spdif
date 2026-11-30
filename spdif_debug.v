// Observation-only debug block for the Colorlight i5 board design.
// ----------------------------------------------------------------------------
// Every counter in this module lives in the e2 clock domain (22.4 MHz).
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
//   ch5 = {k_total, k_gap}
//   ch6 = 0x5A5A5A5A, ch7 = 0xA5A5A5A5 (signatures)
//
// No audio-path signal is modified here: sig_d20 is the net BEFORE the d20
// IOFF. Feeding the IOFF Q back into fabric would prevent IOLOGIC packing.
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module spdif_debug (
    input  wire       e2,             // 22.4 MHz reference clock
    input  wire       reset_e2_n,     // e2-domain reset
    input  wire       k18,            // external S/PDIF reference
    input  wire       sig_d20,        // spdif_out before the d20 IOFF
    input  wire       sig_b1,         // external BCLK
    input  wire [15:0] dbg_packed_sample, // core_clk domain, ~stable per subframe
    input  wire [31:0] dbg_bclk,      // bclk-domain diagnostics
    input  wire [7:0]  dbg_core,      // core_clk-domain diagnostics
    output wire [8*32-1:0] probes
);

    // ---- external-label diagnostics, synchronized into e2 ------------------
    wire [31:0] dbg_bclk_sync;
    wire [7:0]  dbg_core_sync;
    wire [15:0] tx_exp_sync;

    sync_2ff #(.WIDTH(32)) u_sync_bclk (
        .clk(e2), .rst_n(reset_e2_n), .din(dbg_bclk), .dout(dbg_bclk_sync)
    );
    sync_2ff #(.WIDTH(8)) u_sync_core (
        .clk(e2), .rst_n(reset_e2_n), .din(dbg_core), .dout(dbg_core_sync)
    );
    sync_2ff #(.WIDTH(16)) u_sync_packed (
        .clk(e2), .rst_n(reset_e2_n),
        .din(dbg_packed_sample), .dout(tx_exp_sync)
    );

    // ---- K18 decoder + continuity / timing --------------------------------
    wire [23:0] k_sample;
    wire        k_valid;
    wire [2:0]  k_pre;
    wire        k_lock;

    spdif_rx_probe u_rx_k (
        .clk(e2), .reset_n(reset_e2_n), .din(k18),
        .sample(k_sample), .valid(k_valid), .pre(k_pre), .lock(k_lock)
    );

    reg [23:0] k_prev = 24'd0;
    wire [24:0] k_delta = (k_sample >= k_prev) ?
                         (k_sample - k_prev) : (k_prev - k_sample);

    reg [15:0] k_gap_cnt = 16'd0;   // e2 cycles between subframes (~256)
    reg [15:0] k_gap = 16'd0;
    reg [15:0] k_total = 16'd0;     // decoded subframes
    reg [15:0] k_jumps = 16'd0;     // |delta| > 4096
    reg [15:0] k_delta_max = 16'd0; // max |delta|, capped at 65535

    always @(posedge e2) begin
        if (!reset_e2_n) begin
            k_prev <= 24'd0;
            k_gap <= 16'd0; k_gap_cnt <= 16'd0;
            k_total <= 16'd0; k_jumps <= 16'd0; k_delta_max <= 16'd0;
        end else if (k_valid) begin
            k_prev <= k_sample;
            k_gap <= k_gap_cnt;
            k_gap_cnt <= 16'd0;
            k_total <= k_total + 16'd1;
            if (k_delta > 25'd4096)
                k_jumps <= k_jumps + 16'd1;
            if (k_delta[15:0] > k_delta_max)
                k_delta_max <= k_delta[15:0];
        end else if (k_gap_cnt < 16'hFFFF) begin
            k_gap_cnt <= k_gap_cnt + 16'd1;
        end
    end

    // ---- edge-interval observation (resolution: one e2 cycle) --------------
    wire [31:0] d20_jitter_stat;
    wire [31:0] b1_jitter_stat;
    wire [31:0] jitter_bad_stat;

    jitter_mon u_jitter_mon (
        .ref_clk(e2),
        .ref_rst_n(reset_e2_n),
        .sig_d20(sig_d20),
        .sig_b1(sig_b1),
        .d20_stat(d20_jitter_stat),
        .b1_stat(b1_jitter_stat),
        .bad_stat(jitter_bad_stat)
    );

    // ---- d20 payload integrity ---------------------------------------------
    // Legal BMC edge intervals can coexist with a wrong decoded audio word.
    // Compare the decoded net feeding the IOFF with the payload spdif_tx
    // actually packed. tx_exp_sync is settled well before d20_valid asserts.
    // Count only after lock: the decoder can emit one false-preamble sample
    // during startup, and the saturating counter is not cleared until POR.
    wire [23:0] d20_sample;
    wire        d20_valid;
    wire [2:0]  d20_pre;
    wire        d20_lock;

    spdif_rx_probe u_rx_d20 (
        .clk(e2), .reset_n(reset_e2_n), .din(sig_d20),
        .sample(d20_sample), .valid(d20_valid),
        .pre(d20_pre), .lock(d20_lock)
    );

    reg [7:0]  d20_mismatch = 8'd0;
    reg [7:0]  d20_unlock   = 8'd0;
    reg        d20_lock_q   = 1'b0;

    always @(posedge e2) begin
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
    wire [31:0] probe_ch5 = {k_total, k_gap};
    wire [31:0] probe_ch6 = 32'h5A5A5A5A;
    wire [31:0] probe_ch7 = 32'hA5A5A5A5;

    assign probes = {
        probe_ch7, probe_ch6, probe_ch5, probe_ch4,
        probe_ch3, probe_ch2, probe_ch1, probe_ch0
    };

endmodule
