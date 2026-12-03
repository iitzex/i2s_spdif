`default_nettype none
`timescale 1ns / 1ps

// Single-channel parametric EQ: transposed direct-form II (TDF2) biquad,
// signed fixed point.  TDF2 is chosen over direct-form I because the state
// registers keep a Q15-scaled accumulator, which gives much lower round-off
// noise for the near-cancelling numerator/denominator of a peaking filter.
//
//   y[n] = b0*x[n] + s1
//   s1'  = b1*x[n] - a1*y[n] + s2
//   s2'  = b2*x[n] - a2*y[n]
//
// Coefficients are signed 24-bit Q8.15 (actual value = coeff / 32768) and are
// written as explicit two's-complement hex so no synthesizer needs to parse a
// negative literal or unary minus inside a sized constant.
//
// Default set = RBJ "Audio EQ Cookbook" peaking EQ, +3 dB @ 1 kHz, Q = 2,
// Fs = 44.1 kHz:
//   b0 =  1.011964  ->  33160  (0x008188)
//   b1 = -1.922318  -> -62991  (0xFF09F1)
//   b2 =  0.930031  ->  30475  (0x00770B)
//   a1 = -1.922318  -> -62991  (0xFF09F1)
//   a2 =  0.941996  ->  30867  (0x007893)
// Poles are at |z| = 0.9706, so the filter is stable.  Recompute the set
// whenever Fs or the target response changes; Q15 keeps the response within
// ~0.01 dB of the floating-point reference for this filter.
//
// sample_out is registered and updates on sample_valid, so the downstream
// stage sees a stable value for the whole sample slot.
module peq_biquad #(
    parameter signed [23:0] B0 = 24'sh008188,  //  33160
    parameter signed [23:0] B1 = 24'shFF09F1,  // -62991
    parameter signed [23:0] B2 = 24'sh00770B,  //  30475
    parameter signed [23:0] A1 = 24'shFF09F1,  // -62991
    parameter signed [23:0] A2 = 24'sh007893   //  30867
)(
    input  wire               clk,
    input  wire               reset_n,
    input  wire               sample_valid,  // one-cycle pulse per input sample
    input  wire signed [15:0] sample_in,
    output reg  signed [15:0] sample_out,
    output reg  [3:0]         clip_sat    // saturation events, saturate at 15
);

    localparam integer QSHIFT = 15;            // coefficient fractional bits

    // TDF2 state accumulators, same Q15 scale as coeff*sample.
    reg signed [39:0] s1, s2;

    // 1st-order error feedback: truncation remainder carried to the next
    // sample (cleared on saturation).  Reset in the clocked block below.
    reg        [14:0] ef_err;

    // y = b0*x + s1, plus the previous quantization remainder (1st-order
    // error feedback), truncated toward -inf, then saturated.
    //
    // WHY EF: the TDF2 loop feeds the saturated 16-bit output back into the
    // state, so the quantizer nonlinearity + lightly damped poles create
    // limit cycles.  Measured on this coefficient set (tb_peq_biquad):
    //   truncation          -> silence parks at -2 LSB (-84 dBFS), and a
    //                          small DC input comes out ~2 LSB low;
    //   round-to-nearest    -> parks at -23 LSB (-63 dBFS) (P1-2, reverted);
    //   1st-order EF        -> parks at 0, DC mean error 0.0000 LSB.
    // EF carries the discarded fraction (y_in mod 2^15, always in
    // [0, 32767] for the floor quantizer) into the next sample, so the
    // output MEAN tracks the ideal exactly; the residual is a 0/-1 LSB
    // pattern instead of a constant offset.  Arithmetic note: adding the
    // remainder before the shift cannot overflow (|y_acc| << 2^39).
    wire signed [39:0] y_acc   = sample_in * B0 + s1;
    // 17'd0 replication: ef_err is unsigned and non-negative, zero-extension
    // into the 40-bit add is exactly what the model does.
    wire signed [39:0] y_in    = y_acc + {25'd0, ef_err};
    wire signed [39:0] y_shift = y_in >>> QSHIFT;
    wire signed [15:0] y_sat =
        (y_shift > 40'sd32767)  ? 16'sd32767 :
        (y_shift < -40'sd32768) ? -16'sd32768 :
                                  y_shift[15:0];

    // Next state.  Saturation is applied to y, so the feedback loop stays
    // bounded even when the input over-drives the filter.
    //
    // NOTE (P3-3 evaluated and REVERTED): factoring s1_next into
    // (sample_in - y_sat) * B1 when B1 == A1 is arithmetically exact, but
    // synth_ecp5 ALREADY shares the B1/A1 multiplier in this two-multiply
    // form (8 MULT18X18D = 2 biquads x 4: B0, B1&A1 shared, B2, A2), while
    // the factored form maps WORSE: MULT 8 -> 11, TRELLIS_COMB +93, fmax
    // 33.4 -> 28.8 MHz.  Keep the two-multiply form.
    wire signed [39:0] s1_next = sample_in * B1 - y_sat * A1 + s2;
    wire signed [39:0] s2_next = sample_in * B2 - y_sat * A2;

    // real clipping event: shifted accumulator outside signed 16-bit range.
    // (The EF remainder added before the shift can push a borderline value
    //  to +/-full-scale; that is a real saturation, so it counts.)
    wire clip_event = (y_shift > 40'sd32767) || (y_shift < -40'sd32768);

    // On clip the "remainder" is no longer a fraction (y_sat was clamped),
    // so it must not be fed back or the next sample overshoots.
    wire [14:0] ef_next = clip_event ? 15'd0 : y_in[14:0];

    always @(posedge clk) begin
        if (!reset_n) begin
            s1         <= 40'sd0;
            s2         <= 40'sd0;
            ef_err     <= 15'd0;
            sample_out <= 16'sd0;
            clip_sat   <= 4'd0;
        end else if (sample_valid) begin
            s1         <= s1_next;
            s2         <= s2_next;
            ef_err     <= ef_next;
            sample_out <= y_sat;
            if (clip_event && (clip_sat != 4'd15))
                clip_sat <= clip_sat + 4'd1;
        end
    end

endmodule
