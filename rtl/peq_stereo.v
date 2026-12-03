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
module peq_stereo #(
    parameter signed [23:0] B0 = 24'sh008188,  //  33160
    parameter signed [23:0] B1 = 24'shFF09F1,  // -62991
    parameter signed [23:0] B2 = 24'sh00770B,  //  30475
    parameter signed [23:0] A1 = 24'shFF09F1,  // -62991
    parameter signed [23:0] A2 = 24'sh007893   //  30867
)(
    input  wire               clk,
    input  wire               reset_n,
    input  wire               sample_valid,  // one-cycle pulse per interleaved sample
    input  wire               sample_ch,     // real per-word channel: 0=left, 1=right
    input  wire signed [15:0] sample_in,
    output wire signed [15:0] sample_out,
    output reg                sample_ch_out, // channel of the word on sample_out
    output wire [3:0]         dbg_peq_clip   // max saturation count across channels
);

    reg out_ch;          // channel whose filter output is selected

    wire signed [15:0] y_ch0;
    wire signed [15:0] y_ch1;
    wire [3:0]         clip_ch0;
    wire [3:0]         clip_ch1;

    peq_biquad #(
        .B0(B0), .B1(B1), .B2(B2), .A1(A1), .A2(A2)
    ) u_ch0 (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid && !sample_ch),
        .sample_in(sample_in),
        .sample_out(y_ch0),
        .clip_sat(clip_ch0)
    );

    peq_biquad #(
        .B0(B0), .B1(B1), .B2(B2), .A1(A1), .A2(A2)
    ) u_ch1 (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid && sample_ch),
        .sample_in(sample_in),
        .sample_out(y_ch1),
        .clip_sat(clip_ch1)
    );

    // At the strobe edge the enabled filter registers its new output.  Both
    // right-hand sides read the pre-edge value of sample_ch, so out_ch ends up
    // equal to the channel that was just updated, keeping the mux in step with
    // the registered filter outputs.  sample_ch_out carries that same channel
    // so downstream logic tracks the word without assuming any parity.
    always @(posedge clk) begin
        if (!reset_n) begin
            out_ch       <= 1'b0;
            sample_ch_out <= 1'b0;
        end else if (sample_valid) begin
            out_ch       <= sample_ch;
            sample_ch_out <= sample_ch;
        end
    end

    assign sample_out = out_ch ? y_ch1 : y_ch0;
    assign dbg_peq_clip = (clip_ch0 >= clip_ch1) ? clip_ch0 : clip_ch1;

endmodule
