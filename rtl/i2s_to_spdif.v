// I2S -> S/PDIF (IEC 60958 consumer) transmitter wrapper.
//
// This is now a thin capture front-end around spdif_tx.v, the single BMC
// encoder used by both the IP testbenches and the board path.  External
// ports, latency and bitstream are unchanged:
//   clk    : 128 * Fs, master clock of this module
//   bclk   :  64 * Fs = clk/2, synchronous to clk (toggles on posedge clk)
//   i2s_data/lrck change on negedge bclk, are sampled on posedge bclk
//   lrck   : 0 = left (channel A), 1 = right (channel B)
//   I2S MSB is the first bit after an lrck edge (standard I2S, 1-bit delay)
//
// The sample captured during slot N is handed to the encoder at the next
// LRCK edge, so latency remains exactly one channel slot.
//
// C_FRAME_MODE=1 reproduces the original C-bit placement: the old encoder
// computed sf_pending one BCLK slot before its TX handoff (right subframes).
// The board path keeps spdif_tx's default mode 0.
//
// Reference:
//   IEC 60958-1:2021 4.1-4.3 (subframe / biphase-mark / preamble table)

`timescale 1ns / 1ps

module i2s_to_spdif #(
    parameter AUDIO_WIDTH = 16,         // 16 or 24
    parameter I2S_DELAY   = 0           // 1 = standard I2S (MSB 1 BCLK after LRCK)
)(
    input  wire       clk,              // 128*Fs
    input  wire       reset_n,          // synchronous, active low
    input  wire       bclk,             // 64*Fs, synchronous to clk
    input  wire       lrck,             // 0=left, 1=right
    input  wire       i2s_data,
    output wire       spdif_out
);

    reg prev_bclk;
    reg prev_lrck;
    reg [4:0] chan_bit;                 // 0..31 within current channel slot
    reg [AUDIO_WIDTH-1:0] sample;
    reg skip_first;                     // standard I2S: ignore bit after LRCK

    reg [AUDIO_WIDTH-1:0] tx_sample;
    reg tx_valid_hold;

    wire b_rise  =  bclk & ~prev_bclk;
    wire lr_edge =  lrck ^ prev_lrck;

    // The sample value that includes the bit captured on the current edge.
    wire [AUDIO_WIDTH-1:0] sample_next =
        (chan_bit < AUDIO_WIDTH) ? {sample[AUDIO_WIDTH-2:0], i2s_data} : sample;

    always @(posedge clk) begin
        if (!reset_n) begin
            prev_bclk   <= 1'b0;
            prev_lrck   <= 1'b0;
            chan_bit    <= 5'd0;
            skip_first  <= I2S_DELAY[0];
            sample      <= {AUDIO_WIDTH{1'b0}};
            tx_sample   <= {AUDIO_WIDTH{1'b0}};
            // Do not start spdif_tx at reset: it would free-run and drift away
            // from LRCK. Valid is raised one clk before each LRCK edge instead.
            tx_valid_hold <= 1'b0;
        end else begin
            prev_bclk <= bclk;
            prev_lrck <= lrck;

            // LRCK changes on negedge BCLK; the edge is visible one clk BEFORE
            // the following b_rise. spdif_tx sees the still-high hold value at
            // this same posedge and starts its subframe in lockstep.
            if (lr_edge) begin
                chan_bit      <= 5'd0;
                skip_first    <= I2S_DELAY[0];
                tx_valid_hold <= 1'b0;
            end else if (b_rise) begin
                if (skip_first) begin
                    skip_first <= 1'b0;
                end else begin
                    if (chan_bit < AUDIO_WIDTH)
                        sample <= {sample[AUDIO_WIDTH-2:0], i2s_data};

                    if (chan_bit == AUDIO_WIDTH - 1)
                        tx_sample <= sample_next;

                    // Assert valid two BCLKs before the slot ends and hold it
                    // through the LRCK edge. With I2S_DELAY=1 the edge lands on
                    // the chan_bit=31 b_rise itself, so the flag must already be
                    // high. spdif_tx starts at that edge (half_cnt==0) and then
                    // free-runs in lockstep for the rest of the slot.
                    if (chan_bit == 5'd30) begin
                        chan_bit      <= 5'd0;
                        tx_valid_hold <= 1'b1;
                    end else begin
                        chan_bit <= chan_bit + 5'd1;
                    end
                end
            end
        end
    end

    spdif_tx #(
        .AUDIO_WIDTH(AUDIO_WIDTH),
        .VOLUME_GAIN_Q8(256),     // bit-transparent for both widths
        .C_FRAME_MODE(1)          // original IP C-bit placement
    ) u_tx (
        .clk(clk),
        .reset_n(reset_n),
        .sample_valid(tx_valid_hold),
        .sample_in(tx_sample),
        // outputs are not observed in the IP wrapper; unused_* names are
        // exempt from verilator UNUSEDSIGNAL
        .sample_pop(unused_sample_pop),
        .spdif_out(spdif_out),
        .dbg_out_clip(unused_out_clip),
        .dbg_packed_sample(unused_packed_sample),
        // CHANNEL_FROM_SAMPLE defaults to 0, so sample_ch is ignored here
        .sample_ch(1'b0),
        .underrun(unused_underrun)
    );

endmodule
