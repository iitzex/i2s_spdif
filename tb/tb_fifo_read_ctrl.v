// Unit testbench for fifo_read_ctrl (level-based prefill, P1-1).
//
// Uses short prefill/underfill thresholds (8/4) and counter stop (16) so the
// test is fast.  Checks:
//   1. ready is low until rd_level reaches PREFILL_WORDS.
//   2. ready follows rd_valid combinationally.
//   3. ready drops (re-prefills) when rd_level falls below UNDERFILL_WORDS.
//   4. `rd_und` counts gate DISARM events (buffer drains): one per
//      prefilled 1->0 transition; per-subframe tx_underrun pulses do not
//      count (they fire every subframe of a refill window).
//
// `timescale 1ns/1ps
`default_nettype none

module tb_fifo_read_ctrl;
    reg        clk = 1'b0;
    reg        reset_n = 1'b0;
    reg        rd_valid = 1'b0;
    reg        tx_underrun = 1'b0;
    reg [10:0] rd_level = 11'd0;
    wire       ready;
    wire [3:0] underrun_sat;
    wire [10:0] level_min;
    wire [10:0] level_max;
    wire       sticky_ready;

    always #5 clk = ~clk;

    fifo_read_ctrl #(
        .ADDR_W(10),
        .PREFILL_WORDS(8),
        .UNDERFILL_WORDS(4)
    ) dut (
        .clk(clk),
        .reset_n(reset_n),
        .rd_valid(rd_valid),
        .tx_underrun(tx_underrun),
        .rd_level(rd_level),
        .ready(ready),
        .underrun_sat(underrun_sat),
        .level_min(level_min),
        .bypass(1'b0),
        .level_max(level_max)
    );

    fifo_read_ctrl #(
        .ADDR_W(10),
        .PREFILL_WORDS(8),
        .UNDERFILL_WORDS(0)
    ) dut_sticky (
        .clk(clk),
        .reset_n(reset_n),
        .rd_valid(rd_valid),
        .tx_underrun(tx_underrun),
        .rd_level(rd_level),
        .ready(sticky_ready),
        .underrun_sat(),
        .level_min(),
        .bypass(1'b0),
        .level_max()
    );

    integer errors = 0;
    integer bypass_prefilled_err = 0;
    integer i;
    integer exp;

    task automatic check(input [255:0] name, input integer got, input integer expected);
        begin
            if (got !== expected) begin
                $display("ERROR %0s: got %0d expected %0d", name, got, expected);
                errors = errors + 1;
            end else begin
                $display("ok    %0s = %0d", name, got);
            end
        end
    endtask

    // ---- BYPASS=1 variants: prefill sticky-high, no gating ---------------
    // (the g_sticky_prefill and g_rebuffer_prefill generate branches each
    // need their own bypass=1 instance)
    wire bypass_ready;
    wire bypass_sticky_ready;
    fifo_read_ctrl #(
        .ADDR_W(10),
        .PREFILL_WORDS(8),
        .UNDERFILL_WORDS(0)
    ) dut_sticky_bypass (
        .clk(clk),
        .reset_n(reset_n),
        .rd_valid(rd_valid),
        .tx_underrun(),
        .rd_level(rd_level),
        .ready(bypass_sticky_ready),
        .underrun_sat(),
        .level_min(),
        .bypass(1'b1),
        .level_max()
    );

    fifo_read_ctrl #(
        .ADDR_W(10),
        .PREFILL_WORDS(8),
        .UNDERFILL_WORDS(4)
    ) dut_bypass (
        .clk(clk),
        .reset_n(reset_n),
        .rd_valid(rd_valid),
        .tx_underrun(),
        .rd_level(rd_level),
        .ready(bypass_ready),
        .underrun_sat(),
        .level_min(),
        .bypass(1'b1),
        .level_max()
    );

    initial begin
        // Reset: ready low even with rd_valid high and full FIFO.
        rd_valid = 1'b1;
        rd_level = 11'd0;          // empty during reset
        repeat (3) @(posedge clk);
        #1;
        check("ready during reset", ready, 0);
        check("underrun during reset", underrun_sat, 0);

        @(negedge clk);
        reset_n = 1'b1;

        // ---- level-based prefill ------------------------------------------
        // not prefilled yet (just came out of reset); need rd_level >= 8
        @(negedge clk); rd_level = 11'd0;  #1; check("ready level0", ready, 0);
        @(negedge clk); rd_level = 11'd7;  #1; check("ready level7 (<PREFILL)", ready, 0);
        @(posedge clk); #1; check("still not prefilled at level7", ready, 0);
        @(negedge clk); rd_level = 11'd8;  #1;
        @(posedge clk); #1; check("ready at PREFILL_WORDS=8", ready, 1);

        // ready follows rd_valid
        @(negedge clk); rd_valid = 1'b0; #1; check("ready without rd_valid", ready, 0);
        rd_valid = 1'b1; #1; check("ready with rd_valid", ready, 1);

        // ---- underfill: drop below UNDERFILL -> re-prefill ----------------
        @(negedge clk); rd_level = 11'd3;  #1;  // <4
        @(posedge clk); #1;
        check("re-prefill when level<UNDERFILL", ready, 0);
        check("sticky prefill stays armed below watermark", sticky_ready, 1);
        // must climb back to PREFILL_WORDS to re-arm
        @(negedge clk); rd_level = 11'd5;  #1;
        @(posedge clk); #1; check("not ready until PREFILL again", ready, 0);
        @(negedge clk); rd_level = 11'd8;  #1;
        @(posedge clk); #1; check("re-armed at PREFILL", ready, 1);

        // ---- drain events (re-prefill semantics) ---------------------------
        // underrun_sat counts gate DISARMS (prefilled 1->0), one per buffer
        // drain -- NOT per-subframe tx_underrun pulses (the refill window
        // pulses it every subframe, which saturated the old counter within
        // 160 us and blinded it to everything after).
        // The underfill test above already caused drain #1 (level 8 -> 3
        // < UNDERFILL=4 while armed).
        check("drain event from underfill", underrun_sat, 1);

        // tx_underrun pulses alone must not count.
        tx_underrun = 1'b1;
        repeat (20) @(posedge clk); #1;
        check("tx_underrun pulses do not count", underrun_sat, 1);
        tx_underrun = 1'b0;

        // a second disarm counts
        @(negedge clk); rd_level = 11'd3;  #1;
        @(posedge clk); #1;
        @(negedge clk); rd_level = 11'd3;  #1;
        @(posedge clk); #1;
        check("second drain counts", underrun_sat, 2);
        // re-arm so the min/max telemetry below sees the operating state
        @(negedge clk); rd_level = 11'd8;  #1;
        @(posedge clk); #1; check("re-armed again", ready, 1);

        // ---- P2-2 level min/max telemetry ----------------------------
        // Only post-prefill levels are tracked; the operating min is 3.
        if (level_max !== 11'd8) begin
            $display("ERROR level_max got %0d expected 8", level_max); errors=errors+1;
        end
        if (level_min !== 11'd3) begin
            $display("ERROR level_min got %0d expected 3", level_min); errors=errors+1;
        end

        // ---- BYPASS=1 variant: prefill sticky-high, no gating ------------
        // (dut_bypass shares clk/reset_n/rd_level/rd_valid with dut)
        if (bypass_ready !== 1'b1) begin
            $display("ERROR bypass: ready not high at end of flow");
            errors = errors + 1;
        end else
            $display("ok    bypass=1: ready sticky-high (prefill bypassed)");
        if (bypass_sticky_ready !== 1'b1) begin
            $display("ERROR bypass sticky (UNDERFILL=0): ready not high");
            errors = errors + 1;
        end else
            $display("ok    bypass=1 (UNDERFILL=0): ready sticky-high");

        if (errors == 0)
            $display("RESULT: PASS fifo_read_ctrl (level-prefill/underrun/telemetry)");
        else begin
            $display("RESULT: FAIL fifo_read_ctrl errors=%0d", errors);
            $fatal(1, "tb_fifo_read_ctrl failed");
        end
        $finish;
    end


endmodule