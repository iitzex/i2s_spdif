`default_nettype none
`timescale 1ns / 1ps

// Core-clock bootstrap gate and underrun counter for the async FIFO read side.
//
// Level-based startup prefill: hold spdif_tx off until the FIFO contains
// PREFILL_WORDS words. UNDERFILL_WORDS=0 keeps playback armed after startup;
// otherwise it re-prefills if the level falls below the configured threshold.
// COUNTER_STOP matches the original inline 16'd32767 stop value.
module fifo_read_ctrl #(
    parameter integer      ADDR_W          = 10,
    parameter integer      PREFILL_WORDS   = 32,
    parameter integer      UNDERFILL_WORDS = 8
)(
    input  wire       clk,
    input  wire       reset_n,
    input  wire       rd_valid,      // !empty from the async FIFO
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire       tx_underrun,   // kept for interface compat; the drain-event
                                     // counter below supersedes per-subframe
                                     // underrun counting (spdif_tx still pulses
                                     // it every refill subframe)
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [ADDR_W:0] rd_level,  // FIFO occupancy in words
    input  wire       bypass = 1'b0,   // bypass prefill/re-prefill policy
    output wire       ready,
    output reg  [3:0] underrun_sat,
    // FIFO level telemetry after startup prefill; not cleared by underrun.
    output reg  [ADDR_W:0] level_min,
    output reg  [ADDR_W:0] level_max
);

    reg prefilled;

    // sized copies of the threshold parameters (verilator -Wall clean)
    localparam [ADDR_W:0] PREFILL_LEVEL   = PREFILL_WORDS[ADDR_W:0];
    localparam [ADDR_W:0] UNDERFILL_LEVEL = UNDERFILL_WORDS[ADDR_W:0];

    generate
        if (UNDERFILL_WORDS == 0) begin : g_sticky_prefill
            always @(posedge clk) begin
                if (!reset_n)
                    prefilled <= 1'b0;
                else if (bypass)
                    prefilled <= 1'b1;
                else if (!prefilled && (rd_level >= PREFILL_LEVEL))
                    prefilled <= 1'b1;
            end
        end else begin : g_rebuffer_prefill
            always @(posedge clk) begin
                if (!reset_n)
                    prefilled <= 1'b0;
                else if (bypass)
                    prefilled <= 1'b1;
                else if (!prefilled) begin
                    if (rd_level >= PREFILL_LEVEL)
                        prefilled <= 1'b1;
                end else if (rd_level < UNDERFILL_LEVEL) begin
                    prefilled <= 1'b0;
                end
            end
        end
    endgenerate

    // FIFO_BYPASS bypasses prefill/re-prefill, not the async FIFO memory,
    // not CDC, not rd_valid, and not sample_pop. `fifo_async` still buffers.
    // bypass=1 overrides the prefill wait: ready follows rd_valid alone
    // (debug/test mode only; the async FIFO memory and CDC stay in the path).
    assign ready = rd_valid && (prefilled || bypass);

    // Track min/max only after startup prefill, so the boot ramp and
    // reset-time empty levels do not pollute the operating waterline.
    // (Board evidence 2026-12-07: ungated tracking recorded min=4 because the
    // tracker woke mid-ramp when MCLK/BCLK start-up skews differ; gated
    // tracking reads ~1023/1024, the true steady-state waterline.)
    // With sticky prefill (UNDERFILL_WORDS=0) prefilled never deasserts, so
    // the gate cannot stall tracking. With re-buffer prefill the tracking
    // pauses while drained -- that phase is a refill, not operating state.
    always @(posedge clk) begin
        if (!reset_n) begin
            level_min <= PREFILL_LEVEL;
            level_max <= PREFILL_LEVEL;
        end else if (prefilled) begin
            if (rd_level < level_min) level_min <= rd_level;
            if (rd_level > level_max) level_max <= rd_level;
        end
    end

    // Count buffer-DRAIN events: one per gate disarm (prefilled 1 -> 0),
    // i.e. each time the level fell below UNDERFILL_WORDS and playback went
    // into the designed mute-and-refill window.  The previous counter ticked
    // per-subframe tx_underrun pulses, which saturated the 4-bit register
    // within 160 us of the first drain (every refill subframe counted) and
    // blinded it to everything after -- an event counter distinguishes "one
    // transient drain" from "persistent starvation".
    // With UNDERFILL_WORDS=0 (sticky prefill) the gate never disarms, so this
    // counter stays 0 by definition; tx_underrun is kept for interface
    // compatibility only.
    reg prefilled_d;
    always @(posedge clk)
        if (!reset_n)
            prefilled_d <= 1'b0;
        else
            prefilled_d <= prefilled;

    always @(posedge clk) begin
        if (!reset_n)
            underrun_sat <= 4'd0;
        else if (prefilled_d && !prefilled && (underrun_sat != 4'd15))
            underrun_sat <= underrun_sat + 4'd1;
    end

endmodule
