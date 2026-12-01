// Test-only golden reference: the original stand-alone BMC encoder, kept so
// tb_spdif_crosscheck.v can still compare the shared spdif_tx against an
// independent implementation. Not part of the board bitstream.
//
// I2S -> S/PDIF (IEC 60958 consumer) transmitter.
//
// Assumptions (documented in README.md):
//   clk    : 128 * Fs, master clock of this module
//   bclk   :  64 * Fs = clk/2, synchronous to clk (toggles on posedge clk)
//   i2s_data/lrck change on negedge bclk, are sampled on posedge bclk
//   lrck   : 0 = left (channel A), 1 = right (channel B)
//   I2S MSB is the first bit after an lrck edge (standard I2S, 1-bit delay)
//
// Output is biphase-mark encoded, one subframe per channel slot.  Because the
// sample is captured during slot N and transmitted during slot N+1, latency is
// exactly one channel slot (half an audio frame).
//
// Reference:
//   IEC 60958-1:2021 4.1-4.3 (subframe / biphase-mark / preamble table)
//   https://cdn.standards.iteh.ai/samples/101994/f39cdfb50ebe4cb69ad91e0384bb90c0/IEC-60958-1-2021.pdf

module i2s_to_spdif_golden #(
    parameter AUDIO_WIDTH = 16,         // 16 or 24
    parameter I2S_DELAY   = 0           // 1 = standard I2S (MSB 1 BCLK after LRCK)
)(
    input  wire       clk,              // 128*Fs
    input  wire       reset_n,          // synchronous, active low
    input  wire       bclk,             // 64*Fs, synchronous to clk
    input  wire       lrck,             // 0=left, 1=right
    input  wire       i2s_data,
    output reg        spdif_out
);

    // Preamble codes, "preceding state = 0" column of IEC 60958-1 Table 1.
    // The last half-cell of a subframe can be either 0 or 1 (it depends on the
    // parity bit), so the 8 preamble half-cells are inverted when the
    // preceding line state is 1, exactly as the standard's second column.
    localparam [2:0] PRE_Z = 3'd0;      // 11101000, block start / left
    localparam [2:0] PRE_X = 3'd1;      // 11100010, left
    localparam [2:0] PRE_Y = 3'd2;      // 11100100, right

    reg prev_bclk;
    reg prev_lrck;
    reg [4:0] chan_bit;                 // 0..31 within current channel slot
    reg [AUDIO_WIDTH-1:0] sample;

    // sf_data maps to subframe bits 31..4 (preamble is handled separately):
    //   [27]    parity (bit31)
    //   [26]    C      (bit30)
    //   [25]    U      (bit29)
    //   [24]    V      (bit28)
    //   [23:4]  audio  (bits27..8, 20 bits)
    //   [3:0]   AUX    (bits7..4)
    reg [27:0] sf_pending;
    reg [2:0]  pre_pending;
    reg [2:0]  pre_tx;
    reg [27:0] sf_data_tx;

    reg       skip_first;               // standard I2S: ignore bit after LRCK edge

    reg [6:0] tx_cnt;                   // 0..63 half-cells per subframe
    reg       tx_active;
    reg       line_state;               // last driven half-cell level
    reg       pre_inv;                  // invert preamble when preceding state=1

    reg [7:0] frame_cnt;                // 0..191

    wire b_rise  =  bclk & ~prev_bclk;
    wire lr_edge =  lrck ^ prev_lrck;
    // LRCK changes on negedge BCLK; it is visible at the next posedge clk,
    // one clk BEFORE the following b_rise.  Start the subframe right at the
    // LRCK edge so capture and TX handoff use the same edge.
    wire start_tx = lr_edge;

    // Pattern currently being shifted out (pre_tx) and pattern for the
    // subframe handed off at this LRCK edge (pre_pending).  At start_tx the
    // nonblocking update of pre_tx is not yet visible, so the start half-cell
    // must come from pre_pending.
    reg [7:0] pre_pattern;
    reg [7:0] pre_pattern_start;
    always @(*) begin
        case (pre_tx)
            PRE_Z:    pre_pattern = 8'b11101000;
            PRE_X:    pre_pattern = 8'b11100010;
            default:  pre_pattern = 8'b11100100;  // PRE_Y
        endcase
        case (pre_pending)
            PRE_Z:    pre_pattern_start = 8'b11101000;
            PRE_X:    pre_pattern_start = 8'b11100010;
            default:  pre_pattern_start = 8'b11100100;  // PRE_Y
        endcase
    end

    // The sample value that includes the bit captured on the current edge.
    // Using plain `sample` here would assemble one I2S bit too early.
    wire [AUDIO_WIDTH-1:0] sample_next =
        (chan_bit < AUDIO_WIDTH) ? {sample[AUDIO_WIDTH-2:0], i2s_data} : sample;

    // IEC 60958-3 consumer channel status, byte0=0x04 / byte4=0x0B
    // (same as DSPi audio_spdif.c).  One C bit per frame, set only for
    // subframe indices 2, 32, 33, 35 within the 192-frame block.
    wire c_bit = (frame_cnt == 8'd2) || (frame_cnt == 8'd32) ||
                 (frame_cnt == 8'd33) || (frame_cnt == 8'd35);

    // 28-bit payload before parity insertion.
    reg [27:0] sf_base;
    always @(*) begin
        if (AUDIO_WIDTH == 16) begin
            // Standard 16-bit sample occupies subframe bits 27..12.
            // Bits 8..11 (unused audio bits) and AUX (bits 4..7) are zero.
            sf_base = {1'b0, c_bit, 2'b00, sample_next[15:0], 8'b0000};
        end else begin
            // 24-bit sample occupies subframe bits 27..4 (AUX carries LSBs).
            sf_base = {1'b0, c_bit, 2'b00, sample_next[23:4], sample_next[3:0]};
        end
    end

    // ---- I2S capture + subframe assembly + TX handoff ---------------------
    always @(posedge clk) begin
        if (!reset_n) begin
            prev_bclk   <= 1'b0;
            prev_lrck   <= 1'b0;
            chan_bit    <= 5'd0;
            skip_first  <= I2S_DELAY[0];
            sample      <= {AUDIO_WIDTH{1'b0}};
            sf_pending  <= 28'd0;
            pre_pending <= PRE_Z;
            pre_tx      <= PRE_Z;
            sf_data_tx  <= 28'd0;
            frame_cnt   <= 8'd0;
        end else begin
            prev_bclk <= bclk;
            prev_lrck <= lrck;

            // LRCK edge is seen on the falling BCLK edge (TB drives it there).
            if (lr_edge) begin
                chan_bit   <= 5'd0;
                skip_first <= I2S_DELAY[0];
                pre_tx     <= pre_pending;
                sf_data_tx <= sf_pending;
                if (!lrck) begin                   // new left channel => new frame
                    if (frame_cnt == 8'd191)
                        frame_cnt <= 8'd0;
                    else
                        frame_cnt <= frame_cnt + 8'd1;
                end
            end else if (b_rise) begin
                if (skip_first) begin
                    // Standard I2S: the bit right after LRCK belongs to the
                    // previous channel (or is a dummy), not the new MSB.
                    skip_first <= 1'b0;
                end else begin
                    if (chan_bit < AUDIO_WIDTH)
                        sample <= {sample[AUDIO_WIDTH-2:0], i2s_data};

                    if (chan_bit == AUDIO_WIDTH - 1) begin
                        sf_pending <= {^sf_base[26:0], sf_base[26:0]};
                        if (!lrck)
                            pre_pending <= (frame_cnt == 8'd0) ? PRE_Z : PRE_X;
                        else
                            pre_pending <= PRE_Y;
                    end

                    if (chan_bit == 5'd31)
                        chan_bit <= 5'd0;
                    else
                        chan_bit <= chan_bit + 5'd1;
                end
            end
        end
    end

    // ---- BMC transmitter: 8 preamble half-cells + 28 data bits * 2 --------
    // No extra branch needed to hold the line: before the first LRCK edge
    // tx_active is 0 and spdif_out stays low.
    wire is_preamble = (tx_cnt < 8);
    wire [4:0] data_idx = (tx_cnt >= 8) ? ((tx_cnt - 8) >> 1) : 5'd0;
    wire phase       = (tx_cnt - 8) & 1;
    wire data_bit    = sf_data_tx[data_idx];
    wire half_out    = is_preamble ? (pre_pattern[7 - tx_cnt[2:0]] ^ pre_inv) :
                       (phase ? (line_state ^ data_bit) : ~line_state);

    always @(posedge clk) begin
        if (!reset_n) begin
            spdif_out  <= 1'b0;
            line_state <= 1'b0;
            pre_inv    <= 1'b0;
            tx_active  <= 1'b0;
            tx_cnt     <= 7'd0;
        end else if (start_tx) begin
            // IEC 60958 preamble always starts with a transition from the
            // previous line state.  The standard's pattern table is for
            // preceding state = 0; invert it when the preceding state is 1.
            // tx_cnt starts at 1 here; tx_cnt 1..7 emit the remaining 7
            // preamble half-cells, then tx_cnt 8 starts the payload.
            pre_inv    <= line_state;
            spdif_out  <= pre_pattern_start[7] ^ line_state;
            line_state <= pre_pattern_start[7] ^ line_state;
            tx_active  <= 1'b1;
            tx_cnt     <= 7'd1;
        end else if (!tx_active) begin
            spdif_out <= 1'b0;
        end else begin
            spdif_out  <= half_out;
            line_state <= half_out;
            if (tx_cnt == 7'd63)
                tx_cnt <= 7'd0;
            else
                tx_cnt <= tx_cnt + 7'd1;
        end
    end

endmodule
