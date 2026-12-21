`default_nettype none
// S/PDIF IEC 60958 consumer transmitter: the single BMC encoder used by the
// board path and encoder cross-check tests.
//
// Pops one parallel sample per subframe when sample_valid is high. A 16-bit
// sample is scaled by VOLUME_GAIN_Q8 (256 = bit-transparent); a 24-bit sample
// bypasses gain and carries its low nibble in the AUX slot.
// Self-contained 64-half-cell subframe scheduling: one half-cell per clk,
// 64 clk per subframe (frame = L+R = 128 clk = Fs at core_clk = 128*Fs).

`timescale 1ns / 1ps

module spdif_tx #(
    parameter AUDIO_WIDTH    = 16,
    parameter VOLUME_GAIN_Q8 = 256,  // 256=100%; 230=~90%; 224=87.5% (3-bit); 205=80%
    // Board path keeps 0. Mode 1 reproduces the legacy reference's earlier
    // right-subframe handoff for encoder cross-checks.
    parameter integer C_FRAME_MODE = 0,
    // 0: subframe channel uses the free-running `channel` counter (legacy
    //    reference behavior).  1: subframe channel, preamble and C-bit follow
    //    the `sample_ch` of the word being sent (board path), so an upstream
    //    pipeline stage cannot swap L/R.
    parameter integer CHANNEL_FROM_SAMPLE = 0
)(
    input  wire [AUDIO_WIDTH-1:0] sample_in,
    input  wire             sample_valid,
    input  wire             sample_ch,    // channel of sample_in: 0=left, 1=right
    input  wire             clk,
    input  wire             reset_n,
    output wire             sample_pop,
    output reg              spdif_out,
    output wire             underrun,     // subframe started but no fresh sample
    output wire [31:0]      dbg_out_clip,
    output wire [15:0]      dbg_packed_sample, // observation: packed 16-bit payload
    // ILA sample interface for ecp5_jtagg_ila (BRAM capture at top level).
    // Observation only; nothing here feeds the audio path.
    output wire             ila_sample_valid,  // pulse at half_cnt==2
    output wire [31:0]      ila_sample_data,   // {flags, sf_data_tx[27:0]}
    output wire             ila_trigger        // underrun
);

    localparam [2:0] PRE_Z = 3'd0;
    localparam [2:0] PRE_X = 3'd1;
    localparam [2:0] PRE_Y = 3'd2;

    reg [5:0] half_cnt;
    reg [2:0] pre_tx;
    reg [27:0] sf_data_tx;
    reg line_state;
    reg pre_inv;

    reg [7:0] frame_cnt;
    reg channel;
    reg tx_active;

    // Elastic behaviour: if the async FIFO runs dry, repeat the previous
    // sample instead of holding the BMC line. A held line loses S/PDIF
    // framing and is audible as a click; a repeated sample is not.
    reg [AUDIO_WIDTH-1:0] last_sample;
    reg                   last_ch;
    wire tx_valid = sample_valid || tx_active;
    wire [AUDIO_WIDTH-1:0] tx_sample = sample_valid ? sample_in : last_sample;
    wire start_tx = tx_valid && (half_cnt == 6'd0);
    assign sample_pop = sample_valid && (half_cnt == 6'd0);

    // A subframe started but no fresh sample was available: elastic repeat.
    // This is the real underrun event (distinct from sample_pop, which only
    // fires when a fresh sample IS available).
    assign underrun = (half_cnt == 6'd0) && tx_active && !sample_valid;

    // Channel of the word being sent on this subframe.  CHANNEL_FROM_SAMPLE=1
    // takes it from the sample itself; otherwise the free-running counter.
    // Underrun repeat must use the *other* channel than the last started
    // subframe, else preambles repeat (Y,Y,Y...), the C-bit stalls on one
    // channel's positions, and receivers can lose block alignment.
    // last_ch updates at every start_tx, so ~last_ch alternates across
    // consecutive underrun subframes.  (tb_spdif_tx_underrun guards this.)
    wire tx_ch = sample_valid ? sample_ch : ~last_ch;
    wire cur_ch = (CHANNEL_FROM_SAMPLE != 0) ? tx_ch : channel;
    reg sf_ch;   // channel latched at start_tx, stable for ILA flags
    always @(posedge clk)
        if (!reset_n) sf_ch <= 1'b0;
        else if (start_tx) sf_ch <= cur_ch;

    // ---- payload packing (16-bit gain / 24-bit AUX) ------------------------
    wire [19:0] audio20;   // subframe bits 23..4
    wire [3:0]  aux;       // subframe bits 3..0

    generate
    if (AUDIO_WIDTH == 24) begin : g24
        assign audio20 = tx_sample[23:4];
        assign aux     = tx_sample[3:0];
        assign dbg_out_clip = 32'd0;   // no gain stage, no clipping
    end else begin : g16
        // Break the BRAM-output -> gain -> clip combinational chain. The sample
        // is stable for the whole subframe (FIFO rd_data changes only on
        // sample_pop at start_tx; the upstream path holds its sample), so
        // capturing it at start_tx is timing-equivalent but removes the BRAM
        // clk-to-q and the tx_sample mux from the critical path.
        reg signed [15:0] sample_gain_r;
        always @(posedge clk) begin
            if (!reset_n)
                sample_gain_r <= 16'sd0;
            else if (start_tx)
                sample_gain_r <= tx_sample;
        end

        // LEEDH-style wide accumulator + rounding + saturation.
        // Not proprietary LEEDH; still output 16-bit S/PDIF, so not bit-perfect.
        wire signed [15:0] sample_s16 = sample_gain_r;
        wire signed [31:0] scaled_wide =
            (sample_s16 * VOLUME_GAIN_Q8) + 32'sd128;
        wire signed [31:0] scaled_shift = scaled_wide >>> 8;
        wire signed [15:0] sample_scaled =
            (scaled_shift > 32'sd32767)  ? 16'sd32767 :
            (scaled_shift < -32'sd32768) ? -16'sd32768 :
                                          scaled_shift[15:0];

        assign audio20 = {sample_scaled[15:0], 4'b0};
        assign aux     = 4'b0;

        // Count would-be full-scale output samples; gain<1 keeps this at 0.
        reg [31:0] out_clip;
        always @(posedge clk) begin
            if (!reset_n)
                out_clip <= 32'd0;
            else if (reset_n && half_cnt == 6'd1 &&
                     ((sample_scaled == 16'sd32767) ||
                      (sample_scaled == -16'sd32768)))
                out_clip <= out_clip + 32'd1;
        end
        assign dbg_out_clip = out_clip;
    end
    endgenerate

    // 16-bit consumer S/PDIF payload. Mode 0 is the original board bitstream.
    // Mode 1 shifts the right-subframe C bit by one frame to match the I2S IP
    // wrapper, which computes sf_pending one BCLK slot before its TX handoff.
    reg c_subframe_channel;
    always @(posedge clk)
        if (start_tx) c_subframe_channel <= cur_ch;

    wire [7:0] c_frame = (C_FRAME_MODE == 0) ? frame_cnt :
                         (c_subframe_channel ? (frame_cnt - 8'd1) : frame_cnt);
    wire c_bit = (c_frame == 8'd2) || (c_frame == 8'd32) ||
                 (c_frame == 8'd33) || (c_frame == 8'd35);

    wire [26:0] sf_base = {c_bit, 2'b00, audio20, aux};  // old bit27 was a constant 0, never encoded

    wire [2:0] start_pre =
        (cur_ch == 1'b1) ? PRE_Y :
        ((frame_cnt == 8'd0) ? PRE_Z : PRE_X);

    reg [7:0] pre_pattern;
    always @(*) begin
        case (pre_tx)
            PRE_Z:    pre_pattern = 8'b11101000;
            PRE_X:    pre_pattern = 8'b11100010;
            default:  pre_pattern = 8'b11100100;
        endcase
    end

    // All three preamble patterns begin with 111, so the first half-cell of a
    // subframe always drives 1 (XORed with the pre-edge line state).  This
    // replaces the old 8-bit pre_pattern_start table whose only used bit was
    // [7]; the encoder crosscheck tests verify the preamble bit-for-bit.
    wire pre_start_msb = 1'b1;

    wire is_preamble = (half_cnt < 6'd8);
    wire [5:0] half_sub = half_cnt - 6'd8;   // two's complement below 8
    wire [4:0] data_idx = (half_cnt >= 6'd8) ? half_sub[5:1] : 5'd0;
    wire       phase    = half_sub[0];       // bit0 of (x-8) == bit0 of x
    wire data_bit = sf_data_tx[data_idx];
    wire half_out = is_preamble ?
                    (pre_pattern[3'd7 - half_cnt[2:0]] ^ pre_inv) :
                    (phase ? (line_state ^ data_bit) : ~line_state);

    always @(posedge clk) begin
        if (!reset_n) begin
            half_cnt   <= 6'd0;
            pre_tx     <= PRE_Z;
            sf_data_tx <= 28'd0;
            line_state <= 1'b0;
            pre_inv    <= 1'b0;
            frame_cnt  <= 8'd0;
            channel    <= 1'b0;
            tx_active  <= 1'b0;
            last_sample <= {AUDIO_WIDTH{1'b0}};
            last_ch    <= 1'b0;
            spdif_out  <= 1'b0;
        end else if (start_tx) begin
            // First half-cell of preamble. rd_data from FIFO is valid next cycle.
            pre_tx    <= start_pre;
            pre_inv   <= line_state;
            spdif_out <= pre_start_msb ^ line_state;
            line_state <= pre_start_msb ^ line_state;
            last_sample <= tx_sample;
            last_ch    <= cur_ch;
            tx_active <= 1'b1;
            half_cnt  <= 6'd1;

            channel <= ~channel;
            if (cur_ch == 1'b1) begin
                if (frame_cnt == 8'd191)
                    frame_cnt <= 8'd0;
                else
                    frame_cnt <= frame_cnt + 8'd1;
            end
        end else if (!tx_active) begin
            spdif_out <= 1'b0;
        end else begin
            // NOTE: a "hold" branch at half_cnt==0 with no next sample is
            // intentionally absent -- it is unreachable: with tx_active,
            // tx_valid=1 makes start_tx win at half_cnt==0 (elastic repeat
            // of the last sample); with !tx_active the branch above already
            // drives the line quiet.  (A previous hold branch here was dead
            // code -- found by line coverage.)
            spdif_out <= half_out;
            line_state <= half_out;

            // Pack after FIFO rd_data has been loaded by sample_pop at start_tx.
            if (half_cnt == 6'd1)
                sf_data_tx <= {^sf_base[26:0], sf_base[26:0]};

            if (half_cnt == 6'd63)
                half_cnt <= 6'd0;
            else
                half_cnt <= half_cnt + 6'd1;
        end
    end

    // Slot 12..27 of the 28-bit payload: exactly what was BMC-encoded.
    assign dbg_packed_sample = sf_data_tx[23:8];

    // ---- ILA sample interface (ecp5_jtagg_ila at top level) ----------------
    // sf_data_tx is packed at half_cnt==1 and stable at half_cnt==2, so the
    // ILA samples every packed subframe there. sf_data_tx is full 28-bit:
    //   [27] parity, [26] C, [25] V=0, [24] U=0, [23:4] audio20, [3:0] aux.
    // Flag nibble: {underrun, sf_ch, sample_valid, 1'b0}. sf_ch is the
    // channel latched at start_tx: by half_cnt==2 the live cur_ch may
    // already reflect the next sample's channel. Trigger is underrun.
    // This replaces the old FF datapath_ila (DEPTH=4, readout
    // unconnected) with the BRAM ILA in ecp5-JTAGG.
    assign ila_sample_valid = (half_cnt == 6'd2);
    assign ila_sample_data  = {underrun, sf_ch, sample_valid, 1'b0, sf_data_tx};
    assign ila_trigger      = underrun;

endmodule
