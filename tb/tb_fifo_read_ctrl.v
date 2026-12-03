// Unit testbench for fifo_read_ctrl.
//
// Uses a short prefill window (8 cycles) and counter stop (16) so the test is
// fast.  Checks:
//   1. ready is low until the prefill counter reaches PREFILL_CYCLES.
//   2. ready follows rd_valid combinationally.
//   3. the underrun counter ignores pops while the FIFO is not empty and
//      saturates at 15.
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_fifo_read_ctrl tb/tb_fifo_read_ctrl.v \
//       rtl/fifo_read_ctrl.v
//   vvp out/tb_fifo_read_ctrl
// or `make sim_path`.

`timescale 1ns/1ps
`default_nettype none

module tb_fifo_read_ctrl;
    reg        clk = 1'b0;
    reg        reset_n = 1'b0;
    reg        rd_valid = 1'b0;
    reg        sample_pop = 1'b0;
    reg        empty = 1'b0;
    wire       ready;
    wire [3:0] underrun_sat;

    always #5 clk = ~clk;

    fifo_read_ctrl #(
        .PREFILL_CYCLES(16'd8),
        .COUNTER_STOP(16'd16)
    ) dut (
        .clk(clk),
        .reset_n(reset_n),
        .rd_valid(rd_valid),
        .sample_pop(sample_pop),
        .empty(empty),
        .ready(ready),
        .underrun_sat(underrun_sat)
    );

    integer errors = 0;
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

    initial begin
        // Reset: ready low even with rd_valid high.
        rd_valid = 1'b1;
        repeat (3) @(posedge clk);
        #1;
        check("ready during reset", ready, 0);
        check("underrun during reset", underrun_sat, 0);

        @(negedge clk);
        reset_n = 1'b1;

        // Seven cycles: one short of the prefill window.
        for (i = 0; i < 7; i = i + 1) begin
            @(posedge clk);
            #1;
            if (ready) begin
                $display("ERROR ready asserted early at cycle %0d", i + 1);
                errors = errors + 1;
            end
        end

        // Eighth cycle reaches PREFILL_CYCLES.
        @(posedge clk);
        #1;
        check("ready at prefill", ready, 1);

        // Half of the gate is rd_valid.
        @(negedge clk);
        rd_valid = 1'b0;
        #1;
        check("ready without rd_valid", ready, 0);
        rd_valid = 1'b1;
        #1;
        check("ready with rd_valid", ready, 1);

        // Pops without an empty FIFO must not count as underruns.
        sample_pop = 1'b1;
        empty      = 1'b0;
        repeat (3) @(posedge clk);
        #1;
        check("no underrun when not empty", underrun_sat, 0);

        // Empty FIFO pops count up and saturate at 15.
        empty = 1'b1;
        for (i = 0; i < 20; i = i + 1) begin
            @(posedge clk);
            #1;
            exp = (i + 1 > 15) ? 15 : i + 1;
            if (underrun_sat !== exp[3:0]) begin
                $display("ERROR underrun[%0d]: got %0d expected %0d",
                         i, underrun_sat, exp);
                errors = errors + 1;
            end
        end
        check("underrun saturates", underrun_sat, 15);

        if (errors == 0)
            $display("RESULT: PASS fifo_read_ctrl (prefill/underrun)");
        else
            $display("RESULT: FAIL fifo_read_ctrl errors=%0d", errors);
        $finish;
    end
endmodule
