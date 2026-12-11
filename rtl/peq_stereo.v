`default_nettype none
`timescale 1ns / 1ps

// Stereo wrapper for the single-channel peq_biquad.
//
// The board path pops one FIFO word per S/PDIF subframe, so the stream is
// interleaved: L, R, L, R ... at twice the per-channel sample rate.  Running
// one shared biquad on that stream makes the coefficients behave as if Fs
// were doubled (the +3 dB point moves from 1 kHz to 2 kHz) and leaks one
// channel into the other.
//
// This wrapper keeps two independent biquad states and enables each one only
// on its own words, so every channel is filtered at the rate the coefficients
// were designed for.  Channel selection uses the real per-word `sample_ch`
// carried through the FIFO (left=0, right=1); it no longer relies on strobe
// parity, so a dropped sample cannot silently swap the two filters.
//
// sample_out is a combinational mux of two registered filter outputs, so it is
// stable from the strobe edge until the next strobe.  sample_ch_out is
// registered on the same edge as the enabled filter, so it always names the
// channel of the word currently presented on sample_out; it stays valid for
// the whole subframe slot, matching how spdif_tx latches the sample.
//
// NOTE: this wrapper adds one registered stage relative to feeding spdif_tx
// directly.  Downstream channel use should track sample_ch_out, which moves
// through the same pipeline, rather than assume any fixed parity.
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
// P3-2B: ports are 24-bit; the bound is scale-relative (|y| <= 0.9924 * 2^23).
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
    input  wire               peq_bypass = 1'b0, // bypass filter; keep channel + sample_pop
    // Coefficient bank select (from fs_detect): 0 = 44.1 kHz set, 1 = 48 kHz
    // set.  On a bank change the biquad state is cleared once (stale state
    // would ring at the old poles for thousands of samples).
    input  wire               bank = 1'b0,
    input  wire signed [23:0] sample_in,
    output wire signed [23:0] sample_out,
    output reg                sample_ch_out, // channel of the word on sample_out
    output wire [3:0]         dbg_peq_clip,  // max saturation count across channels
    output wire               clip_ev        // one-cycle pulse: either channel clipped
);

    // 48 kHz bank: same RBJ recipe at Fs=48000, same k=0.65 scaling.
    // Headroom verified offline: k*sum|h| = 0.6455 < 1 (44.1k: 0.6450).
    localparam signed [23:0] B0_48 = 24'sh00541E;  //  21534
    localparam signed [23:0] B1_48 = 24'shFF5F6F;  // -41105
    localparam signed [23:0] B2_48 = 24'sh004DD6;  //  19926
    localparam signed [23:0] A1_48 = 24'shFF08F9;  // -63239
    localparam signed [23:0] A2_48 = 24'sh007929;  //  31017

    wire signed [23:0] cb0 = bank ? B0_48 : B0;
    wire signed [23:0] cb1 = bank ? B1_48 : B1;
    wire signed [23:0] cb2 = bank ? B2_48 : B2;
    wire signed [23:0] ca1 = bank ? A1_48 : A1;
    wire signed [23:0] ca2 = bank ? A2_48 : A2;

    // One-sample state clear when the bank changes.
    reg bank_q;
    always @(posedge clk)
        if (!reset_n) bank_q <= 1'b0;
        else if (sample_valid) bank_q <= bank;
    wire bank_chg = sample_valid && (bank != bank_q);

// ---------------------------------------------------------------------------
// Two independent TDF2 biquad instances, one per channel.  When
// peq_bypass=1 the filter is skipped (sample_out = sample_in) and the
// biquads are effectively idle (sample_valid gated off).
// ---------------------------------------------------------------------------

reg out_ch;          // channel whose filter output is selected

wire signed [23:0] y_ch0;
wire signed [23:0] y_ch1;
wire [3:0]         clip_ch0;
wire [3:0]         clip_ch1;

// Left-channel biquad (enabled when sample_ch == 0 && !peq_bypass)
wire clip_ev_ch0;
wire clip_ev_ch1;
peq_biquad u_ch0 (
    .clk(clk),
    .reset_n(reset_n),
    .sample_valid(sample_valid && !sample_ch && !peq_bypass),
    .state_clr(bank_chg),
    .b0(cb0), .b1(cb1), .b2(cb2), .a1(ca1), .a2(ca2),
    .sample_in(sample_in),
    .sample_out(y_ch0),
    .clip_sat(clip_ch0),
    .clip_ev(clip_ev_ch0)
);

// Right-channel biquad (enabled when sample_ch == 1 && !peq_bypass)
peq_biquad u_ch1 (
    .clk(clk),
    .reset_n(reset_n),
    .sample_valid(sample_valid && sample_ch && !peq_bypass),
    .state_clr(bank_chg),
    .b0(cb0), .b1(cb1), .b2(cb2), .a1(ca1), .a2(ca2),
    .sample_in(sample_in),
    .sample_out(y_ch1),
    .clip_sat(clip_ch1),
    .clip_ev(clip_ev_ch1)
);

// ---------------------------------------------------------------------------
// Channel selection: the filter that was just enabled drives sample_ch_out.
// Both right-hand sides read the pre-edge value of sample_ch, so out_ch ends
// up equal to the channel that was just updated, keeping the mux in step with
// the registered filter outputs.  sample_ch_out carries that same channel
// so downstream logic tracks the word without assuming any parity.
// ---------------------------------------------------------------------------
always @(posedge clk) begin
    if (!reset_n) begin
        out_ch       <= 1'b0;
        sample_ch_out <= 1'b0;
    end else if (sample_valid) begin
        out_ch       <= sample_ch;
        sample_ch_out <= sample_ch;
    end
end

// Combinational mux: when peq_bypass is active, pass sample_in directly;
// otherwise select the filter output for the channel just updated.
assign sample_out = peq_bypass ? sample_in : (out_ch ? y_ch1 : y_ch0);

// Diagnostic: maximum saturation count across both channels.
// When bypass is active both counters are held at 0 (biquads idle).
assign dbg_peq_clip = peq_bypass ? 4'd0 : ((clip_ch0 >= clip_ch1) ? clip_ch0 : clip_ch1);

// Clip event pulse: any channel clipped this cycle (bypass idles the
// biquads, so no events can fire in bypass).
assign clip_ev = !peq_bypass && (clip_ev_ch0 || clip_ev_ch1);

endmodule
