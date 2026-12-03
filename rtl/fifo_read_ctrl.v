`default_nettype none
`timescale 1ns / 1ps

// Core-clock bootstrap gate and underrun counter for the async FIFO read side.
//
// Level-based prefill (P1-1): instead of a fixed time window, hold spdif_tx
// off until the FIFO actually contains PREFILL_WORDS words, then drop back to
// waiting if it drains below UNDERFILL_WORDS.  This handles a late-starting
// source and re-prefills after pause/resume, and lowers start latency from a
// ~3.9 ms time window to ~PREFILL_WORDS words.  `rd_valid` still gates reads.
// COUNTER_STOP matches the original inline 16'd32767 stop value.
module fifo_read_ctrl #(
    parameter integer      ADDR_W          = 10,
    parameter integer      PREFILL_WORDS   = 32,
    parameter integer      UNDERFILL_WORDS = 8
)(
    input  wire       clk,
    input  wire       reset_n,
    input  wire       rd_valid,
    // kept for interface stability; the underrun source is now tx_underrun
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire       sample_pop,
    input  wire       empty,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire       tx_underrun,   // subframe started with no fresh sample
    input  wire [ADDR_W:0] rd_level,  // FIFO occupancy in words
    output wire       ready,
    output reg  [3:0] underrun_sat,
    // P2-2 FIFO level telemetry (since reset; not cleared by underrun)
    output reg  [ADDR_W:0] level_min,
    output reg  [ADDR_W:0] level_max
);

    reg prefilled;

    // sized copies of the threshold parameters (verilator -Wall clean)
    localparam [ADDR_W:0] PREFILL_LEVEL   = PREFILL_WORDS[ADDR_W:0];
    localparam [ADDR_W:0] UNDERFILL_LEVEL = UNDERFILL_WORDS[ADDR_W:0];

    always @(posedge clk) begin
        if (!reset_n)
            prefilled <= 1'b0;
        else if (!prefilled) begin
            if (rd_level >= PREFILL_LEVEL)
                prefilled <= 1'b1;
        end else if (rd_level < UNDERFILL_LEVEL) begin
            prefilled <= 1'b0;
        end
    end

    assign ready = rd_valid && prefilled;

    // P2-2: track min/max occupancy to observe drift/starvation before
    // shrinking depth or changing prefill/underfill thresholds.  min starts
    // at full (a level of 0 then lowers it); max starts at 0.
    always @(posedge clk) begin
        if (!reset_n) begin
            level_min <= {(ADDR_W+1){1'b1}};
            level_max <= {(ADDR_W+1){1'b0}};
        end else begin
            if (rd_level < level_min) level_min <= rd_level;
            if (rd_level > level_max) level_max <= rd_level;
        end
    end

    // Count real underruns: a subframe started but no fresh sample was
    // available (spdif_tx repeats the previous sample).  The old condition
    // `sample_pop && empty` could never fire because sample_pop already
    // implies !empty; `sample_pop`/`empty` are kept as inputs for interface
    // stability.  `sample_pop` still must not be counted.
    always @(posedge clk) begin
        if (!reset_n)
            underrun_sat <= 4'd0;
        else if (tx_underrun && (underrun_sat != 4'd15))
            underrun_sat <= underrun_sat + 4'd1;
    end

endmodule
