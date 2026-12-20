`default_nettype none
`timescale 1ns / 1ps

// Multi-band PEQ engine: N_BANDS cascaded TDF2 biquads, time-multiplexed on
// ONE shared 24x24 multiplier (both channels share it; L and R pops are 64
// core_clk cycles apart and a band update takes 7 cycles, so no overlap).
//
// WHY time-multiplexing: dedicated per-band multiplies cost ~9 MULT18X18D
// per biquad (24x24 signed), so 4 bands x 2 channels would need ~36 DSPs on
// a 28-DSP part.  Sequencing the 5 multiplies of each band update (b0*x,
// b1*x, a1*y, b2*x, a2*y) through one shared multiplier keeps the math
// bit-identical to the single-band peq_biquad while cutting the PEQ to ~3
// DSPs; core_clk has >4x timing headroom (24.3 MHz max vs 5.6 MHz actual)
// and a 2-band update (14 cycles) fits inside the 64-cycle subframe slot.
//
// Math per band (identical to peq_biquad: Q8.15 coefficients, 48-bit
// accumulator, 1st-order error feedback at the output quantizer):
//   y_acc = x*b0 + s1
//   y_in  = y_acc + ef                      (EF residue, zero-extended)
//   y     = sat(y_in >>> 15)                (24-bit, saturation counted)
//   s1'   = x*b1 - y*a1 + s2
//   s2'   = x*b2 - y*a2
//   ef'   = clip ? 0 : y_in[14:0]
// The bands cascade: x of band k+1 = y of band k.  A transparent band
// (b0=1.0, b1=b2=a1=a2=0) is bit-exact pass-through (x*32768 >>> 15 = x and
// the EF residue stays 0), so unused bands do not disturb the response.
//
// Timing contract vs the old peq_stereo+peq_biquad pair: sample_out and
// sample_ch_out are registered together at the end of the update (~14 cycles
// after the pop, still inside the 64-cycle subframe slot), so spdif_tx
// latches the same (sample, channel) pairing at the same start_tx edges as
// before -- transmission skew is unchanged.
//
// Bank switch (state_clr): clears the s1/s2/EF state of ALL bands of BOTH
// channels and zeroes the output for that sample.  (The old wrapper only
// cleared the channel of the first post-switch word; the other channel kept
// stale state and rang at the old poles -- fixed here.)
module peq_engine #(
    parameter integer N_BANDS = 2,   // bands per channel (cascaded)
    parameter integer N_BANKS = 2    // coefficient banks (e.g. 44.1k / 48k)
)(
    input  wire               clk,
    input  wire               reset_n,
    input  wire               sample_valid, // one-cycle pulse per interleaved sample
    input  wire               sample_ch,    // channel of the popped word: 0=left, 1=right
    input  wire               state_clr,    // bank switched: clear all band state
    input  wire               peq_bypass,   // pass sample_in through (paired with ch)
    input  wire               bank,         // coefficient bank select
    // packed coefficient ROM: index = (bank*N_BANDS + band)*5 + sel,
    // sel = {B0,B1,B2,A1,A2}; group i occupies bits [i*120 +: 120]
    input  wire [N_BANKS*N_BANDS*5*24-1:0] coeffs,
    input  wire signed [23:0] sample_in,
    output reg  signed [23:0] sample_out,
    output reg                sample_ch_out,
    output wire [3:0]         dbg_peq_clip, // max saturating count across channels
    output wire               clip_ev,      // one-cycle pulse: any band clipped
    output wire               busy,         // mid-update (coefficients in use)
    output wire [7:0]         dbg           // TEMP debug: {state[2:0], busy, 4'b0}
);

    localparam integer QSHIFT = 15;
    localparam integer W_ACC  = 48;
    localparam integer W_OUT  = 24;
    localparam integer W_ERR  = 15;
    localparam signed [W_ACC-1:0] OUT_MAX_ACC = 48'sd8388607;
    localparam signed [W_ACC-1:0] OUT_MIN_ACC = -48'sd8388608;
    localparam signed [W_OUT-1:0] OUT_MAX     = 24'sd8388607;
    localparam signed [W_OUT-1:0] OUT_MIN     = -24'sd8388608;
    localparam [3:0]              CLIP_SAT_MAX = 4'd15;

    // ---- FSM ----------------------------------------------------------------
    localparam [2:0] S_IDLE   = 3'd0;
    localparam [2:0] S_MUL_B0 = 3'd1;   // mult_r  <= x*b0
    localparam [2:0] S_Y      = 3'd2;   // y = sat((mult_r + s1 + ef) >>> 15)
    localparam [2:0] S_MUL_B1 = 3'd3;   // mult_r  <= x*b1
    localparam [2:0] S_MUL_A1 = 3'd4;   // mult_r2 <= y*a1
    localparam [2:0] S_UPD1   = 3'd5;   // s1' = mult_r - mult_r2 + s2; mult_r <= x*b2
    localparam [2:0] S_MUL_A2 = 3'd6;   // mult_r2 <= y*a2
    localparam [2:0] S_UPD2   = 3'd7;   // s2' = mult_r - mult_r2; outputs on last band

    /* verilator lint_off PROCASSINIT */
    reg [2:0] state    = S_IDLE;
    reg [2:0] band_cnt = 3'd0;          // band currently being processed
    reg       ch_reg   = 1'b0;          // channel of the word in flight
    /* verilator lint_on PROCASSINIT */

    assign busy = (state != S_IDLE);
    assign dbg = {state, busy, 4'b0};

    // shared multiplier outputs (both channels, all bands, all selects)
    /* verilator lint_off PROCASSINIT */
    reg signed [W_ACC-1:0] mult_r  = {W_ACC{1'b0}};
    reg signed [W_ACC-1:0] mult_r2 = {W_ACC{1'b0}};
    /* verilator lint_on PROCASSINIT */

    // word in flight (band cascade input)
    /* verilator lint_off PROCASSINIT */
    reg signed [23:0] x_reg = 24'sd0;
    /* verilator lint_on PROCASSINIT */

    // per-channel, per-band TDF2 state + EF; index = ch*N_BANDS + band
    reg signed [W_ACC-1:0] s1_acc [0:2*N_BANDS-1];
    reg signed [W_ACC-1:0] s2_acc [0:2*N_BANDS-1];
    reg [W_ERR-1:0]        ef_err [0:2*N_BANDS-1];

    // y of the current band (held for the A1/A2 multiplies and the output)
    /* verilator lint_off PROCASSINIT */
    reg signed [W_OUT-1:0] y_sat_r = 24'sd0;
    /* verilator lint_on PROCASSINIT */

    // coefficient select: group index = bank*N_BANDS + band_cnt
    localparam integer N_GRP = N_BANKS*N_BANDS;
    localparam integer GRP_W = (N_GRP <= 1) ? 1 : $clog2(N_GRP);
    wire [GRP_W-1:0]  grp   = (bank ? N_BANDS[GRP_W-1:0] : {GRP_W{1'b0}})
                              + band_cnt[GRP_W-1:0];
    wire [15:0] cbase = grp * 16'd120;
    wire [4:0]  csel  = (state == S_MUL_B0) ? 5'd0 :
                        (state == S_MUL_B1) ? 5'd1 :
                        (state == S_UPD1)   ? 5'd2 :
                        (state == S_MUL_A1) ? 5'd3 :
                        (state == S_MUL_A2) ? 5'd4 : 5'd0;
    wire signed [23:0] c_coeff = $signed(coeffs[cbase + csel*24 +: 24]);

    // state index for the word in flight
    wire [GRP_W-1:0] sidx = (ch_reg ? N_BANDS[GRP_W-1:0] : {GRP_W{1'b0}})
                            + band_cnt[GRP_W-1:0];

    // y quantizer (combinational, evaluated in S_Y)
    wire signed [W_ACC-1:0] y_acc   = mult_r + s1_acc[sidx];
    wire signed [W_ACC-1:0] y_in    = y_acc + {{(W_ACC-W_ERR){1'b0}}, ef_err[sidx]};
    wire signed [W_ACC-1:0] y_shift = y_in >>> QSHIFT;
    wire                    clip    = (y_shift > OUT_MAX_ACC) || (y_shift < OUT_MIN_ACC);
    wire signed [W_OUT-1:0] y_sat   =
        (y_shift > OUT_MAX_ACC) ? OUT_MAX :
        (y_shift < OUT_MIN_ACC) ? OUT_MIN :
                                  y_shift[W_OUT-1:0];
    wire [W_ERR-1:0] ef_next = clip ? {W_ERR{1'b0}} : y_in[W_ERR-1:0];

    // per-channel saturating clip counters (any band of the channel)
    /* verilator lint_off PROCASSINIT */
    reg [3:0] clip_sat0 = 4'd0;
    reg [3:0] clip_sat1 = 4'd0;
    /* verilator lint_on PROCASSINIT */
    assign dbg_peq_clip = (clip_sat0 >= clip_sat1) ? clip_sat0 : clip_sat1;
    assign clip_ev = (state == S_Y) && clip;

    integer i;

    always @(posedge clk) begin
        if (!reset_n) begin
            state       <= S_IDLE;
            band_cnt    <= 3'd0;
            sample_out  <= {W_OUT{1'b0}};
            sample_ch_out <= 1'b0;
            clip_sat0   <= 4'd0;
            clip_sat1   <= 4'd0;
            for (i = 0; i < 2*N_BANDS; i = i + 1) begin
                s1_acc[i] <= {W_ACC{1'b0}};
                s2_acc[i] <= {W_ACC{1'b0}};
                ef_err[i] <= {W_ERR{1'b0}};
            end
        end else begin
/* verilator coverage_off */
            case (state)
                S_IDLE: begin
                    if (sample_valid) begin
                        if (peq_bypass) begin
                            // pass-through, paired with the channel label
                            sample_out    <= sample_in;
                            sample_ch_out <= sample_ch;
                        end else if (state_clr) begin
                            // bank switch: zero output for this sample; the
                            // state clear itself happens below (both channels)
                            sample_out    <= {W_OUT{1'b0}};
                            sample_ch_out <= sample_ch;
                        end else begin
                            band_cnt <= 3'd0;
                            x_reg    <= sample_in;
                            ch_reg   <= sample_ch;
                            state    <= S_MUL_B0;
                        end
                    end
                end

                S_MUL_B0: begin
                    mult_r <= x_reg * c_coeff;      // sel 0: b0
                    state  <= S_Y;
                end

                S_Y: begin
                    y_sat_r <= y_sat;
                    ef_err[sidx] <= ef_next;
                    if (clip) begin
                        if (ch_reg == 1'b0) begin
                            if (clip_sat0 != CLIP_SAT_MAX)
                                clip_sat0 <= clip_sat0 + 4'd1;
                        end else if (clip_sat1 != CLIP_SAT_MAX) begin
                            clip_sat1 <= clip_sat1 + 4'd1;
                        end
                    end
                    state <= S_MUL_B1;
                end

                S_MUL_B1: begin
                    mult_r <= x_reg * c_coeff;      // sel 1: b1
                    state  <= S_MUL_A1;
                end

                S_MUL_A1: begin
                    mult_r2 <= y_sat_r * c_coeff;   // sel 3: a1
                    state   <= S_UPD1;
                end

                S_UPD1: begin
                    s1_acc[sidx] <= mult_r - mult_r2 + s2_acc[sidx];
                    mult_r <= x_reg * c_coeff;      // sel 2: b2
                    state  <= S_MUL_A2;
                end

                S_MUL_A2: begin
                    mult_r2 <= y_sat_r * c_coeff;   // sel 4: a2
                    state   <= S_UPD2;
                end

                S_UPD2: begin
                    s2_acc[sidx] <= mult_r - mult_r2;
                    if (band_cnt == N_BANDS[2:0] - 3'd1) begin
                        // cascade complete: outputs move together, mid-slot,
                        // so spdif_tx latches the same pairing as before
                        sample_out    <= y_sat_r;
                        sample_ch_out <= ch_reg;
                        band_cnt      <= 3'd0;
                        state         <= S_IDLE;
                    end else begin
                        // cascade: next band's input is this band's output
                        x_reg    <= y_sat_r;
                        band_cnt <= band_cnt + 3'd1;
                        state    <= S_MUL_B0;
                    end
                end

                default: state <= S_IDLE;
            endcase
/* verilator coverage_on */

            // bank switch: clear ALL bands of BOTH channels once, at the pop
            if (sample_valid && state == S_IDLE && state_clr) begin
                for (i = 0; i < 2*N_BANDS; i = i + 1) begin
                    s1_acc[i] <= {W_ACC{1'b0}};
                    s2_acc[i] <= {W_ACC{1'b0}};
                    ef_err[i] <= {W_ERR{1'b0}};
                end
            end
        end
    end

endmodule
