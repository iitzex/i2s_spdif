`default_nettype none
`timescale 1ns / 1ps

// BCLK-domain input diagnostics for the board audio path.
//
// Extracted from i2s_spdif_fifo so that module stays wiring only.  All four
// counters saturate; they are read over JTAG and are not part of the audio
// data path.
//
//   peak_pos : highest non-negative sample seen (16'h8000 = none yet)
//   clip_sat : number of full-scale samples
//   drop_sat : number of writes refused because the FIFO was full
//   jump_sat : number of implausible sample-to-sample steps (> 60000)
module i2s_input_mon (
    input  wire               bclk,
    input  wire               reset_n,
    input  wire               wr_en,
    input  wire signed [15:0] sample,
    input  wire               fifo_full,
    output reg  [15:0]        peak_pos,
    output reg  [3:0]         clip_sat,
    output reg  [3:0]         drop_sat,
    output reg  [3:0]         jump_sat
);

    reg signed [15:0] prev;
    reg signed [16:0] diff;

    always @(posedge bclk) begin
        if (!reset_n) begin
            prev     <= 16'sd0;
            peak_pos <= 16'h8000;
            clip_sat <= 4'd0;
            drop_sat <= 4'd0;
            jump_sat <= 4'd0;
        end else begin
            if (wr_en && fifo_full && (drop_sat != 4'd15))
                drop_sat <= drop_sat + 4'd1;

            if (wr_en) begin
                if (!sample[15] && (sample > $signed(peak_pos)))
                    peak_pos <= sample;
                if (((sample == 16'sd32767) || (sample == -16'sd32768)) &&
                    (clip_sat != 4'd15))
                    clip_sat <= clip_sat + 4'd1;
                // temp used immediately; blocking is intentional here
                /* verilator lint_off BLKSEQ */
                diff = sample - prev;
                /* verilator lint_on BLKSEQ */
                if (((diff > 17'sd60000) || (diff < -17'sd60000)) &&
                    (jump_sat != 4'd15))
                    jump_sat <= jump_sat + 4'd1;
                prev <= sample;
            end
        end
    end

endmodule
