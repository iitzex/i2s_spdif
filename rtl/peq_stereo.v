`default_nettype none
`timescale 1ns / 1ps

// Stereo wrapper for the multi-band peq_engine.
//
// The board path pops one FIFO word per S/PDIF subframe, so the stream is
// interleaved: L, R, L, R ... at twice the per-channel sample rate.  The
// engine keeps per-channel, per-band state and processes each popped word
// through the cascaded bands, so every channel is filtered at the rate the
// coefficients were designed for.  Channel selection uses the real per-word
// `sample_ch` carried through the FIFO (left=0, right=1); it no longer relies
// on strobe parity, so a dropped sample cannot silently swap the two filters.
//
// sample_out and sample_ch_out are registered together at the end of the
// engine update (~14 core_clk cycles after the strobe, inside the same
// subframe slot), so the (sample, channel) pairing that spdif_tx latches at
// each start_tx edge is unchanged relative to the old single-biquad pair.
//
// NOTE: this wrapper adds one registered stage relative to feeding spdif_tx
// directly.  Downstream channel use should track sample_ch_out, which moves
// through the same pipeline, rather than assume any fixed parity.
//
// peq_bypass passes sample_in through registered (paired with sample_ch_out);
// the old wrapper's combinational bypass is gone -- bypass is a test path,
// and the registered form keeps the (sample, channel) pairing intact.
//
// Board coefficients = the peq_biquad canonical +3 dB @ 1 kHz / Q=2 numerator
// scaled by k = 0.65.  Reason: that peaking filter can reach 1.527x full scale
// for some bounded inputs (1.412x for a 1 kHz sine burst), and VOLUME_GAIN is
// applied AFTER the PEQ, so it cannot stop the filter itself from saturating
// on loud material.  With the numerator scaled by k <= 1/1.527 the output of
// ANY input in [-32768, 32767] is bounded by 0.9923 * 32768 = 32517 LSB, so
// internal saturation (the audible hard clipping) cannot happen, while the
// +3 dB EQ shape is preserved to within coefficient rounding.  Cost: the whole
// response sits ~3.7 dB lower (1 kHz ends up at -0.74 dB vs the input).
// 0.65 instead of 0.655 leaves a 251 LSB margin after Q8.15 rounding.
//
// Bands: band 0 is the EQ above; bands 1..N_BANDS-1 are transparent bypass
// (b0 = 1.0, rest 0) -- bit-exact pass-through, so the measured response of
// the cascade equals the single-band response until real coefficients are
// added.  host/peq_response.py reads the B0/B1/B2/A1/A2(_48) constants below
// and models the cascade, so band 0 coefficients stay parser-compatible.
module peq_stereo #(
    // 44.1 kHz bank (RBJ peaking +3 dB @ 1 kHz / Q=2, scaled by k=0.65).
    parameter signed [23:0] B0 = 24'sh005432,  //  21554 = round( 33160 * 0.65)
    parameter signed [23:0] B1 = 24'shFF6010,  // -40944 = round(-62991 * 0.65)
    parameter signed [23:0] B2 = 24'sh004D61,  //  19809 = round( 30475 * 0.65)
    parameter signed [23:0] A1 = 24'shFF09F1,  // -62991 (poles unchanged)
    parameter signed [23:0] A2 = 24'sh007893   //  30867 (poles unchanged)
)(
    input  wire               clk,
    input  wire               reset_n,
    input  wire               sample_valid,  // one-cycle pulse per interleaved sample
    input  wire               sample_ch,     // real per-word channel: 0=left, 1=right
    input  wire               peq_bypass,    // bypass filter; keep channel + sample_pop
    // Coefficient bank select (from fs_detect): 0 = 44.1 kHz set, 1 = 48 kHz
    // set.  On a bank change ALL band state is cleared once (stale state
    // would ring at the old poles for thousands of samples).
    input  wire               bank = 1'b0,
    // runtime coefficient loading (ER2 writes observed by ecp5_jtagg_ila);
    // port defaults keep JTAG-less instantiations (tests) at the compiled
    // coefficients
    input  wire               jclk = 1'b0,
    input  wire               er2_commit = 1'b0,
    input  wire [6:0]         er2_wdata = 7'd0,
    input  wire signed [23:0] sample_in,
    output wire signed [23:0] sample_out,
    output wire               sample_ch_out, // channel of the word on sample_out
    output wire [3:0]         dbg_peq_clip,  // max saturation count across channels
    output wire               clip_ev,       // one-cycle pulse: either channel clipped
    output wire [31:0]        dbg_coef       // TEMP debug: loader state
);

    // 48 kHz bank: same RBJ recipe at Fs=48000, same k=0.65 scaling.
    // Headroom verified offline: k*sum|h| = 0.6455 < 1 (44.1k: 0.6450).
    localparam signed [23:0] B0_48 = 24'sh00541E;  //  21534
    localparam signed [23:0] B1_48 = 24'shFF5F6F;  // -41105
    localparam signed [23:0] B2_48 = 24'sh004DD6;  //  19926
    localparam signed [23:0] A1_48 = 24'shFF08F9;  // -63239
    localparam signed [23:0] A2_48 = 24'sh007929;  //  31017

    // transparent bypass band: b0 = 1.0 (Q8.15), everything else zero
    localparam signed [23:0] BP_B0   = 24'sh008000;  // 1.0
    localparam signed [23:0] BP_ZERO = 24'sd0;

    // One-sample state clear when the bank changes.
    reg bank_q;
    always @(posedge clk)
        if (!reset_n) bank_q <= 1'b0;
        else if (sample_valid) bank_q <= bank;
    wire bank_chg = sample_valid && (bank != bank_q);

    // Coefficient ROM for peq_engine, group index = bank*N_BANDS + band.
    // Group 0 = 44.1k EQ, group 1 = 44.1k bypass, group 2 = 48k EQ,
    // group 3 = 48k bypass.  Each group: {B0,B1,B2,A1,A2}, LSB group first.
    wire [479:0] coef_defaults = {
        /* group 3: 48k bypass  */ BP_ZERO, BP_ZERO, BP_ZERO, BP_ZERO, BP_B0,
        /* group 2: 48k EQ      */ A2_48,   A1_48,   B2_48,   B1_48,   B0_48,
        /* group 1: 44.1k bypass*/ BP_ZERO, BP_ZERO, BP_ZERO, BP_ZERO, BP_B0,
        /* group 0: 44.1k EQ    */ A2,      A1,      B2,      B1,      B0
    };

    // runtime coefficient file: POR = the compiled constants above; ER2
    // writes (0x6E data / 0x6F commit / 0x6D commit+clear) replace it
    wire [479:0] coeffs;
    wire         coef_clr;
    wire         engine_busy;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [7:0]   engine_dbg;   // peq_engine TEMP debug (unused here)
    /* verilator lint_on UNUSEDSIGNAL */
    peq_coef_load #(
        .N_BITS(480)
    ) u_coef_load (
        .jclk(jclk),
        .er2_commit(er2_commit),
        .er2_wdata(er2_wdata),
        .clk(clk),
        .reset_n(reset_n),
        .engine_busy(engine_busy),
        .sample_valid(sample_valid),
        .defaults(coef_defaults),
        .active(coeffs),
        .clr_sticky(coef_clr),
        .dbg(dbg_coef)
    );

    peq_engine #(
        .N_BANDS(2),
        .N_BANKS(2)
    ) u_engine (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid),
        .sample_ch(sample_ch),
        .state_clr(bank_chg | coef_clr),
        .busy(engine_busy),
        .dbg(engine_dbg),
        .peq_bypass(peq_bypass),
        .bank(bank),
        .coeffs(coeffs),
        .sample_in(sample_in),
        .sample_out(sample_out),
        .sample_ch_out(sample_ch_out),
        .dbg_peq_clip(dbg_peq_clip),
        .clip_ev(clip_ev)
    );

endmodule
