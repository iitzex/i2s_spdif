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
// were designed for.  The wrapper does not know which parity is left or right;
// because both filters are identical, swapping the labels is acoustically
// irrelevant.
//
// sample_out is a combinational mux of two registered filter outputs, so it is
// stable from the strobe edge until the next strobe.  A dropped sample can
// swap which state sees which parity, but that only exchanges two identical
// filters.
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
    input  wire signed [15:0] sample_in,
    output wire signed [15:0] sample_out
);

    reg ch     = 1'b0;   // channel of the next popped word
    reg out_ch = 1'b0;   // channel whose filter output is selected

    wire signed [15:0] y_ch0;
    wire signed [15:0] y_ch1;

    peq_biquad #(
        .B0(B0), .B1(B1), .B2(B2), .A1(A1), .A2(A2)
    ) u_ch0 (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid && !ch),
        .sample_in(sample_in),
        .sample_out(y_ch0)
    );

    peq_biquad #(
        .B0(B0), .B1(B1), .B2(B2), .A1(A1), .A2(A2)
    ) u_ch1 (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(sample_valid && ch),
        .sample_in(sample_in),
        .sample_out(y_ch1)
    );

    // At the strobe edge the enabled filter registers its new output.  Both
    // right-hand sides read the pre-edge value of ch, so out_ch ends up equal
    // to the channel that was just updated, keeping the mux in step with the
    // registered filter outputs.
    always @(posedge clk) begin
        if (!reset_n) begin
            ch     <= 1'b0;
            out_ch <= 1'b0;
        end else if (sample_valid) begin
            ch     <= ~ch;
            out_ch <= ch;
        end
    end

    assign sample_out = out_ch ? y_ch1 : y_ch0;

endmodule
