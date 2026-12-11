// Single-channel parametric EQ: transposed direct-form II (TDF2) biquad,
// signed fixed point.  TDF2 is chosen over direct-form I because the state
// registers keep a Q15-scaled accumulator, which gives much lower round-off
// noise for the near-cancelling numerator/denominator of a peaking filter.
//
//   y[n] = b0*x[n] + s1
//   s1'  = b1*x[n] - a1*y[n] + s2
//   s2'  = b2*x[n] - a2*y[n]
//
// (state registers here are named s1_acc / s2_acc)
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
// PEQ biquad filter (TDF2 form).  Coefficients are signed 24-bit Q8.15,
// supplied as RUNTIME INPUTS (P3-1: the wrapper bank-selects the 44.1 kHz /
// 48 kHz sets from fs_detect; they were compile-time generics before).
// sample_out is registered and updates on sample_valid, so the downstream
// stage sees a stable value for the whole sample slot.
//
// P3-2B: input/output are 24-bit (samples are MSB-aligned into 24 bits
// upstream); the 16-bit truncation happens AFTER the filter, not here.
// W_ACC scales with the sample width: max transient state ~ (|B1|+|A1|+|B2|)
// * 2^23 * 2^15 < 2^41, so 48 bits keeps the same ~9-bit headroom the 40-bit
// accumulator had over the 16-bit path.
module peq_biquad (
    input  wire               clk,
    input  wire               reset_n,
    input  wire               sample_valid, // one-cycle pulse per input sample
    input  wire               state_clr,    // clear filter state this sample (bank switch)
    input  wire signed [23:0] b0,
    input  wire signed [23:0] b1,
    input  wire signed [23:0] b2,
    input  wire signed [23:0] a1,
    input  wire signed [23:0] a2,
    input  wire signed [23:0] sample_in,
    output reg  signed [23:0] sample_out,
    output reg  [3:0]         clip_sat,   // saturation events, saturate at 15, cleared on reset
    output wire               clip_ev     // one-cycle pulse per clip event
);

    localparam integer QSHIFT = 15;            // coefficient fractional bits
    localparam integer W_ACC  = 48;            // accumulator width (24-bit samples + Q15 + headroom)
    localparam integer W_OUT  = 24;            // output width
    localparam integer W_ERR  = QSHIFT;        // error feedback residue width
    // saturation thresholds in accumulator (Q15 output) scale
    localparam signed [W_ACC-1:0] OUT_MAX_ACC = 48'sd8388607;    //  2^23-1
    localparam signed [W_ACC-1:0] OUT_MIN_ACC = -48'sd8388608;   // -2^23
    localparam signed [W_OUT-1:0] OUT_MAX     = 24'sd8388607;
    localparam signed [W_OUT-1:0] OUT_MIN     = -24'sd8388608;
    localparam [3:0]              CLIP_SAT_MAX = 4'd15;

    // TDF2 state accumulators, same Q15 scale as coeff*sample.
    reg signed [W_ACC-1:0] s1_acc, s2_acc;

    // 1st-order error feedback: truncation remainder carried to the next sample.
    // W_ERR=15 bits covers the full [0, 2^QSHIFT-1] residue range, preserving
    // DC accuracy (the EF carry makes the output mean track the ideal exactly).
    reg [W_ERR-1:0] ef_err;

    // Output quantizer: y = b0*x + s1_acc + previous remainder, truncated
    // toward -inf (arithmetic >>>), then saturated.
    //
    // WHY EF: the TDF2 loop feeds the saturated output back into the
    // state, so the quantizer nonlinearity + lightly damped poles create
    // limit cycles.  Measured on this coefficient set (tb_peq_biquad):
    //   truncation          -> silence parks at -2 LSB (-84 dBFS), and a
    //                          small DC input comes out ~2 LSB low;
    //   round-to-nearest    -> parks at -23 LSB (-63 dBFS) (reverted);
    //   1st-order EF        -> parks at 0, DC mean error 0.0000 LSB.
    // EF carries the discarded fraction (y_in mod 2^QSHIFT, always in
    // [0, 2^QSHIFT-1] for the floor quantizer) into the next sample, so the
    // output MEAN tracks the ideal exactly.  Adding the remainder before
    // the shift cannot overflow (|y_acc| < 2^(W_ACC-1)).
    wire signed [W_ACC-1:0] y_acc = $signed(sample_in * b0 + s1_acc);
    // Full-WIDTH EF residue positioned in LSBs of y_in.
    // { {W_ACC-W_ERR{1'b0}}, ef_err } zero-extends the W_ERR-bit residue
    // to W_ACC bits, aligned for addition with y_acc.
    wire signed [W_ACC-1:0] y_in    = y_acc + { {W_ACC-W_ERR{1'b0}}, ef_err };
    wire signed [W_ACC-1:0] y_shift = y_in >>> QSHIFT;

    // saturation: shifted accumulator outside signed 24-bit range.
    // (The EF remainder added before the shift can push a borderline value to
    // +/-full-scale; that is a real saturation, so it counts.)
    wire clip = (y_shift > OUT_MAX_ACC) || (y_shift < OUT_MIN_ACC);

    wire signed [W_OUT-1:0] y_sat =
        (y_shift > OUT_MAX_ACC) ? OUT_MAX :
        (y_shift < OUT_MIN_ACC) ? OUT_MIN :
                                  y_shift[W_OUT-1:0];

    // Next state.  Saturation is applied to y, so the feedback loop stays
    // bounded even when the input over-drives the filter.
    //
    // Keep the two-multiply form: synth_ecp5 already shares the B1/A1 multiplier
    // (8 MULT18X18D = 2 biquads x 4: B0, B1&A1 shared, B2, A2), while
    // the factored form maps WORSE: MULT 8 -> 11, TRELLIS_COMB +93, fmax
    // 33.4 -> 28.8 MHz.  Keep the two-multiply form.
    wire signed [W_ACC-1:0] s1_acc_next = sample_in * b1 - y_sat * a1 + s2_acc;
    wire signed [W_ACC-1:0] s2_acc_next = sample_in * b2 - y_sat * a2;

    // On clip the "remainder" is no longer a fraction (y_sat was clamped),
    // so it must not be fed back or the next sample overshoots.
    wire [W_ERR-1:0] ef_next = clip ? {W_ERR{1'b0}} : y_in[W_ERR-1:0];

    // ------------------------------------------------------------------
    // Filter state + EF register + output (single process, sample-rate).
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!reset_n) begin
            s1_acc    <= {W_ACC{1'b0}};
            s2_acc    <= {W_ACC{1'b0}};
            ef_err    <= {W_ERR{1'b0}};
            sample_out<= {W_OUT{1'b0}};
        end else if (sample_valid) begin
            if (state_clr) begin
                // coefficient bank switched: stale state would ring at the
                // old poles for thousands of samples; start the new set clean.
                s1_acc    <= {W_ACC{1'b0}};
                s2_acc    <= {W_ACC{1'b0}};
                ef_err    <= {W_ERR{1'b0}};
                sample_out<= {W_OUT{1'b0}};
            end else begin
                s1_acc    <= s1_acc_next;
                s2_acc    <= s2_acc_next;
                ef_err    <= ef_next;
                sample_out<= y_sat;
            end
        end
    end

    // clip_sat: 4-bit saturating counter, cleared on reset.
    // Increments on each clip event (qualified by sample_valid implicitly
    // since clip is only meaningful during sample processing).
    always @(posedge clk) begin
        if (!reset_n)
            clip_sat <= 4'd0;
        else if (sample_valid && clip && (clip_sat != CLIP_SAT_MAX))
            clip_sat <= clip_sat + 4'd1;
    end

    // Free-running event pulse (NOT gated by the saturating counter's cap):
    // feeds the JTAG ch11 free-running clip-event counter so saturation
    // events are still visible after clip_sat pins at 15.
    assign clip_ev = sample_valid && clip;

endmodule
