// Self-checking testbench for ref_stability_mon.v
// ---------------------------------------------------------------------------
// Verifies the reference-frequency/stability path end to end with a small gate
// (GATE_LOG2=6 -> 64 reference cycles = 2560 ns) so simulation stays fast:
//
//   1. DUT = 12.5 MHz (80 ns period, exactly 32 edges/gate):
//        -> dut_stat tag F5, edges==32, spread small.
//   2. Step DUT to 15.625 MHz (64 ns period, exactly 40 edges/gate):
//        -> edges==40, spread grows by the 32->40 step.
//   3. Freeze the DUT (dropout) for two gates:
//        -> edges collapses to 0, spread saturates high.
//
// ref_clk is offset 3 ns from the DUT edge grid so the two clocks never
// coincide in simulation (avoids 0-delay races in the CDC).
// ---------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_ref_stability_mon;

    localparam integer GATE = 64;   // must match GATE_LOG2=6

    reg ref_clk = 1'b0;
    reg ref_rst_n = 1'b0;
    reg dut_clk = 1'b0;
    reg dut_rst_n = 1'b0;

    // DUT half-period (ns). 40 -> 80 ns period (12.5 MHz);
    // 32 -> 64 ns period (15.625 MHz).  Variable delay is legal in iverilog.
    integer dut_half = 40;
    reg     dut_run = 1'b1;

    wire [31:0] dut_stat;
    wire [31:0] spread_stat;

    ref_stability_mon #(.GATE_LOG2(6), .DUT_CNT_W(24)) uut (
        .ref_clk(ref_clk),
        .ref_rst_n(ref_rst_n),
        .dut_clk(dut_clk),
        .dut_rst_n(dut_rst_n),
        .dut_stat(dut_stat),
        .spread_stat(spread_stat)
    );

    // Reference: 40 ns period, first rising edge at t=3.
    initial begin
        #3;
        forever #20 ref_clk = ~ref_clk;
    end

    // DUT clock: free-runs unless dut_run is low (dropout injection).
    initial begin
        forever begin
            if (!dut_run)
                #40;
            else
                #dut_half dut_clk = ~dut_clk;
        end
    end

    integer errors = 0;

    task wait_ref;
        input integer n;
        begin
            repeat (n) @(posedge ref_clk);
        end
    endtask

    task check;
        input condition;
        input [255:0] msg;
        begin
            if (!condition) begin
                $display("ERROR %0s", msg);
                errors = errors + 1;
            end
        end
    endtask

    wire [23:0] edges  = dut_stat[23:0];
    wire [7:0]  gates  = spread_stat[23:16];
    wire [15:0] spread = spread_stat[15:0];

    initial begin
        // Reset both domains.
        ref_rst_n = 1'b0;
        dut_rst_n = 1'b0;
        wait_ref(4);
        ref_rst_n = 1'b1;
        dut_rst_n = 1'b1;

        // ---- 1. 12.5 MHz -> 32 edges/gate -------------------------------
        wait_ref(3 * GATE + 8);
        $display("A dut_stat=%08h spread=%08h edges=%0d gates=%0d spread=%0d",
                 dut_stat, spread_stat, edges, gates, spread);
        check(dut_stat[31:24] == 8'hF5, "A dut_stat signature");
        check(spread_stat[31:24] == 8'hF6, "A spread_stat signature");
        check(edges >= 24'd31 && edges <= 24'd33, "A edges ~= 32");
        check(spread <= 16'd2, "A spread small on a stable clock");
        check(gates >= 8'd1, "A at least one compared gate");

        // ---- 2. step to 15.625 MHz -> 40 edges/gate ---------------------
        dut_half = 32;
        wait_ref(4 * GATE + 8);
        $display("B dut_stat=%08h spread=%08h edges=%0d gates=%0d spread=%0d",
                 dut_stat, spread_stat, edges, gates, spread);
        check(edges >= 24'd39 && edges <= 24'd41, "B edges ~= 40 after step");
        check(spread >= 16'd6, "B spread grew across the 32->40 step");

        // ---- 3. dropout: freeze the DUT --------------------------------
        dut_run = 1'b0;
        wait_ref(3 * GATE + 8);
        $display("C dut_stat=%08h spread=%08h edges=%0d gates=%0d spread=%0d",
                 dut_stat, spread_stat, edges, gates, spread);
        check(edges <= 24'd1, "C edges collapse during dropout");
        check(spread >= 16'd20, "C spread saturates during dropout");

        if (errors == 0)
            $display("RESULT: PASS ref_stability_mon (frequency, step, dropout)");
        else begin
            $display("RESULT: FAIL ref_stability_mon (%0d errors)", errors);
            $fatal(1, "tb_ref_stability_mon failed");
        end
        $finish;
    end

    initial begin
        wait_ref(200 * GATE);
        $display("RESULT: FAIL timeout");
        $fatal(1, "tb_ref_stability_mon failed");
    end

endmodule
