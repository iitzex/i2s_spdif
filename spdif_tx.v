// S/PDIF transmitter for independent core_clk domain.
// Pops one 16-bit sample per subframe when sample_valid is high.
// Self-contained 64-half-cell subframe scheduling (128 clk per subframe).
module spdif_tx #(
    parameter VOLUME_GAIN_Q8 = 256   // 256=100%; 230=~90%; 205=80%
)(
    input  wire        clk,
    input  wire        reset_n,
    input  wire        sample_valid,
    input  wire [15:0] sample_in,
    output wire        sample_pop,
    output reg         spdif_out,
    output wire [31:0] dbg_out_clip,
    output wire [15:0] dbg_packed_sample  // observation only: packed 16-bit payload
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
    reg [15:0] last_sample = 16'd0;
    wire tx_valid = sample_valid || tx_active;
    wire [15:0] tx_sample = sample_valid ? sample_in : last_sample;
    wire start_tx = tx_valid && (half_cnt == 6'd0);
    assign sample_pop = sample_valid && (half_cnt == 6'd0);

    // LEEDH-style wide accumulator + rounding + saturation.
    // Not proprietary LEEDH; still output 16-bit S/PDIF, so not bit-perfect.
    wire signed [15:0] sample_s16 = tx_sample;
    wire signed [31:0] scaled_wide =
        (sample_s16 * VOLUME_GAIN_Q8) + 32'sd128;
    wire signed [31:0] scaled_shift = scaled_wide >>> 8;
    wire signed [15:0] sample_scaled =
        (scaled_shift > 32'sd32767)  ? 16'sd32767 :
        (scaled_shift < -32'sd32768) ? -16'sd32768 :
                                      scaled_shift[15:0];

    // 16-bit consumer S/PDIF payload. C bit placement matches i2s_to_spdif.
    wire c_bit = (frame_cnt == 8'd2) || (frame_cnt == 8'd32) ||
                 (frame_cnt == 8'd33) || (frame_cnt == 8'd35);

    wire [27:0] sf_base = {1'b0, c_bit, 2'b00, sample_scaled[15:0], 8'b0000};

    reg [31:0] out_clip = 32'd0;

    wire [2:0] start_pre =
        (channel == 1'b1) ? PRE_Y :
        ((frame_cnt == 8'd0) ? PRE_Z : PRE_X);

    reg [7:0] pre_pattern;
    reg [7:0] pre_pattern_start;
    always @(*) begin
        case (pre_tx)
            PRE_Z:    pre_pattern = 8'b11101000;
            PRE_X:    pre_pattern = 8'b11100010;
            default:  pre_pattern = 8'b11100100;
        endcase
        case (start_pre)
            PRE_Z:    pre_pattern_start = 8'b11101000;
            PRE_X:    pre_pattern_start = 8'b11100010;
            default:  pre_pattern_start = 8'b11100100;
        endcase
    end

    wire is_preamble = (half_cnt < 6'd8);
    wire [4:0] data_idx = (half_cnt >= 6'd8) ? ((half_cnt - 6'd8) >> 1) : 5'd0;
    wire phase = (half_cnt - 6'd8) & 1'b1;
    wire data_bit = sf_data_tx[data_idx];
    wire half_out = is_preamble ?
                    (pre_pattern[3'd7 - half_cnt[2:0]] ^ pre_inv) :
                    (phase ? (line_state ^ data_bit) : ~line_state);

    // Count would-be full-scale output samples; gain<1 should keep this at 0.
    always @(posedge clk) begin
        if (!reset_n)
            out_clip <= 32'd0;
        else if (reset_n && half_cnt == 6'd1 &&
                 ((sample_scaled == 16'sd32767) || (sample_scaled == -16'sd32768)))
            out_clip <= out_clip + 32'd1;
    end
    assign dbg_out_clip = out_clip;
    // Slot 12..27 of the 28-bit payload: exactly what was BMC-encoded.
    assign dbg_packed_sample = sf_data_tx[23:8];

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
            last_sample <= 16'd0;
            spdif_out  <= 1'b0;
        end else if (start_tx) begin
            // First half-cell of preamble. rd_data from FIFO is valid next cycle.
            pre_tx    <= start_pre;
            pre_inv   <= line_state;
            spdif_out <= pre_pattern_start[3'd7] ^ line_state;
            line_state <= pre_pattern_start[3'd7] ^ line_state;
            last_sample <= tx_sample;
            tx_active <= 1'b1;
            half_cnt  <= 6'd1;

            channel <= ~channel;
            if (channel == 1'b1) begin
                if (frame_cnt == 8'd191)
                    frame_cnt <= 8'd0;
                else
                    frame_cnt <= frame_cnt + 8'd1;
            end
        end else if (!tx_active) begin
            spdif_out <= 1'b0;
        end else if (half_cnt == 6'd0) begin
            // Subframe boundary with no next sample; hold.
            half_cnt <= half_cnt;
        end else begin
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

endmodule
