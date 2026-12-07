`default_nettype none
`timescale 1ns / 1ps

// BCLK-domain input diagnostics for the board audio path.
//
// Extracted from i2s_spdif_fifo so that module stays wiring only.  All
// counters saturate; they are read over JTAG and are not part of the audio
// data path.
//
//   peak_pos : highest non-negative sample seen (16'h8000 = none yet)
//   clip_sat : number of full-scale samples
//   drop_sat : number of writes refused because the FIFO was full
//   jump_sat : number of implausible sample-to-sample steps (> 60000)
//   gap_sat  : number of inter-write gaps longer than GAP_MIN_CYCLES
//   gap_max  : longest inter-write gap, in bclk cycles (saturating)
//
// gap_sat/gap_max answer "did the source stop feeding words?" directly: a
// healthy BCLK (64*Fs) produces one wr_en every 32 rising edges, so a gap far
// above 32 is a source stall, not a FIFO problem.  The first pulse after
// reset is ignored because its timer includes POR time.
module i2s_input_mon #(
    parameter integer GAP_MIN_CYCLES = 64
)(
    input  wire               bclk,
    input  wire               reset_n,
    input  wire               wr_en,
    input  wire signed [15:0] sample,
    input  wire               fifo_full,
    output reg  [15:0]        peak_pos,
    output reg  [3:0]         clip_sat,
    output reg  [3:0]         drop_sat,
    output reg  [3:0]         jump_sat,
    output reg  [7:0]         gap_sat,
    output reg  [15:0]        gap_max
);

    reg signed [15:0] prev;
    reg signed [16:0] diff;

    // Inter-write gap timer: bclk cycles since the last wr_en pulse.
    localparam [16:0] GAP_MIN = GAP_MIN_CYCLES[16:0];
    reg [15:0] gap_timer;
    // gap_timer starts at 0; first gap measurement is 1 bclk cycle, but is implicitly ignored due to POR time (see gap_seen logic)
    reg        gap_seen;
    wire [16:0] gap_now = {1'b0, gap_timer} + 17'd1;

    always @(posedge bclk) begin
        if (!reset_n) begin
            prev      <= 16'sd0;
            peak_pos  <= 16'h8000;
            clip_sat  <= 4'd0;
            drop_sat  <= 4'd0;
            jump_sat  <= 4'd0;
            gap_sat   <= 8'd0;
            gap_max   <= 16'd0;
            gap_timer <= 16'd0;
            gap_seen  <= 1'b0;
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

                if (gap_seen) begin
                    if (gap_now > GAP_MIN) begin
                        if (gap_sat != 8'hFF)
                            gap_sat <= gap_sat + 8'd1;
                    end
                    if (gap_now > {1'b0, gap_max}) begin
                        gap_max <= (gap_now > 17'hFFFF) ? 16'hFFFF
                                                        : gap_now[15:0];
                    end
                end else begin
                    gap_seen <= 1'b1;
                end
                gap_timer <= 16'd0;
            end else if (gap_timer != 16'hFFFF) begin
                gap_timer <= gap_timer + 16'd1;
            end
        end
    end

endmodule
