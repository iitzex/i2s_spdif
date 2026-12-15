`timescale 1ns / 1ps
// Negative test: illegal parameters must $fatal at time 0.
// Select the bad case with -DBAD_DEPTH / -DBAD_POST / -DBAD_PRE_MIN.
// The Makefile runs each case and expects a non-zero exit; reaching the
// $display below means the guard failed to fire.
module tb_datapath_ila_bram_guard;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    localparam DATA_W = 32;
`ifdef BAD_DEPTH
    localparam DEPTH = 12;        // not a power of two
    localparam POST_LEN = 4;
    localparam PRE_MIN = 4;
`elsif BAD_DEPTH1
    localparam DEPTH = 1;         // must be >= 2
    localparam POST_LEN = 0;
    localparam PRE_MIN = 0;
`elsif BAD_POST
    localparam DEPTH = 16;
    localparam POST_LEN = 16;     // must be < DEPTH
    localparam PRE_MIN = 4;
`elsif BAD_POST_NEG
    localparam DEPTH = 16;
    localparam POST_LEN = -1;     // must be >= 0
    localparam PRE_MIN = 4;
`elsif BAD_PRE_NEG
    localparam DEPTH = 16;
    localparam POST_LEN = 4;
    localparam PRE_MIN = -1;      // must be >= 0
`else
    localparam DEPTH = 16;
    localparam POST_LEN = 4;
    localparam PRE_MIN = 17;      // must be <= DEPTH
`endif

    datapath_ila_bram #(
        .DATA_W(DATA_W), .DEPTH(DEPTH), .POST_LEN(POST_LEN), .PRE_MIN(PRE_MIN)
    ) dut (
        .clk(clk), .reset_n(1'b0), .arm(1'b0), .capture_en(1'b1),
        .sample_valid(1'b0), .data(32'd0), .trigger(1'b0),
        .rd_clk(clk), .rd_rewind(1'b0), .rd_advance(1'b0),
        .rd_data(), .triggered_rd(), .frozen_rd(),
        .triggered(), .frozen(), .sample_count(), .last_data(),
        .trigger_snapshot(), .capture_len(), .trig_offset()
    );

    initial begin
        repeat (4) @(posedge clk);
        $display("GUARD NOT TRIGGERED");
        $finish;
    end
endmodule
