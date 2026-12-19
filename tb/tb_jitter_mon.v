// Self-checking testbench for jitter_mon.v
// Verifies: nominal intervals, min/max tracking, and latched anomaly counters.
// Signals are driven 1 ns after a posedge; the DUT samples on negedges, so
// there is a clean half-cycle of setup margin.
`timescale 1ns / 1ps

module tb_jitter_mon;

    reg ref_clk = 1'b0;
    reg rst_n = 1'b0;
    reg sig_spdif = 1'b0;
    reg sig_b1 = 1'b0;

    wire [31:0] spdif_stat;
    wire [31:0] b1_stat;
    wire [31:0] bad_stat;

    integer errors = 0;

    jitter_mon uut (
        .ref_clk(ref_clk),
        .ref_rst_n(rst_n),
        .sig_spdif(sig_spdif),
        .sig_b1(sig_b1),
        .spdif_stat(spdif_stat),
        .b1_stat(b1_stat),
        .bad_stat(bad_stat)
    );

    always #10 ref_clk = ~ref_clk;

    // One spdif_out edge every `iv` ref_clk cycles.
    task drive_d20_edge;
        input integer iv;
        begin
            @(posedge ref_clk);
            #1 sig_spdif = ~sig_spdif;
            repeat (iv - 1) @(posedge ref_clk);
        end
    endtask

    // One b1 rising edge every `iv` ref_clk cycles (short high pulse).
    task drive_b1_rising;
        input integer iv;
        begin
            @(posedge ref_clk);
            #1 sig_b1 = 1'b1;
            @(posedge ref_clk);
            #1 sig_b1 = 1'b0;
            repeat (iv - 2) @(posedge ref_clk);
        end
    endtask

    // For the injected-anomaly case the exact max / count depends on the
    // first post-reset edge phase, so only assert the behaviour that matters:
    // signature, the injected short interval in min, and a latched count.
    task check_anomaly;
        input [31:0] got;
        input [7:0]  exp_sig;
        input [3:0]  exp_min;
        input [255:0] tag;
        begin
            if ((got[31:24] !== exp_sig) ||
                (got[23:20] !== exp_min) ||
                (got[15:0] === 16'd0)) begin
                $display("FAIL %0s: got=%08h  want sig=%02h min=%h cnt>0",
                         tag, got, exp_sig, exp_min);
                errors = errors + 1;
            end else begin
                $display("PASS %0s: %08h", tag, got);
            end
        end
    endtask

    task check;
        input [31:0] got;
        input [7:0]  exp_sig;
        input [3:0]  exp_min;
        input [3:0]  exp_max;
        input [15:0] exp_cnt;
        input [255:0] tag;
        begin
            if ((got[31:24] !== exp_sig) ||
                (got[23:20] !== exp_min) ||
                (got[19:16] !== exp_max) ||
                (got[15:0]  !== exp_cnt)) begin
                $display("FAIL %0s: got=%08h  want sig=%02h min=%h max=%h cnt=%h",
                         tag, got, exp_sig, exp_min, exp_max, exp_cnt);
                errors = errors + 1;
            end else begin
                $display("PASS %0s: %08h", tag, got);
            end
        end
    endtask

    initial begin : stimulus
        rst_n = 0;
        repeat (4) @(posedge ref_clk);
        rst_n = 1;
        repeat (4) @(posedge ref_clk);

        // ---- nominal phase -------------------------------------------------
        // spdif_out: 10 edges at 4 cycles, then 10 edges at 8 cycles.
        // b1 : toggles every 4 cycles -> rising interval 8 cycles.
        fork : nominal
            begin : spdif_nominal
                integer i;
                for (i = 0; i < 10; i = i + 1) begin
                    repeat (4) @(posedge ref_clk);
                    #1 sig_spdif = ~sig_spdif;
                end
                for (i = 0; i < 10; i = i + 1) begin
                    repeat (8) @(posedge ref_clk);
                    #1 sig_spdif = ~sig_spdif;
                end
                // legal preamble run: 3 half-cells = 12 ref_clk cycles
                for (i = 0; i < 5; i = i + 1) begin
                    repeat (12) @(posedge ref_clk);
                    #1 sig_spdif = ~sig_spdif;
                end
            end
            begin : b1_nominal
                integer i;
                for (i = 0; i < 20; i = i + 1) begin
                    repeat (4) @(posedge ref_clk);
                    #1 sig_b1 = ~sig_b1;
                end
            end
        join

        repeat (4) @(posedge ref_clk);
        check(spdif_stat, 8'hC2, 4'h4, 4'hC, 16'd0, "nominal spdif_out");
        check(b1_stat,  8'hC3, 4'h8, 4'h8, 16'd0, "nominal b1");

        // ---- anomaly phase --------------------------------------------------
        // Reset first so counters start clean, then inject exactly one
        // 3-cycle spdif_out interval and one 7-cycle b1 rising interval.
        rst_n = 0;
        repeat (4) @(posedge ref_clk);
        rst_n = 1;
        repeat (4) @(posedge ref_clk);
        #1 sig_b1 = 1'b0;

        fork : anomaly
            begin : spdif_anomaly
                repeat (5) drive_d20_edge(4);
                drive_d20_edge(3);
                repeat (5) drive_d20_edge(4);
            end
            begin : b1_anomaly
                repeat (5) drive_b1_rising(8);
                drive_b1_rising(7);
                repeat (5) drive_b1_rising(8);
            end
        join

        repeat (4) @(posedge ref_clk);
        check_anomaly(spdif_stat, 8'hC2, 4'h3, "anomaly spdif_out");
        check_anomaly(b1_stat,  8'hC3, 4'h7, "anomaly b1");
        if ((bad_stat[31:24] !== 8'hC4) ||
            (bad_stat[23:16] !== 8'd3) ||
            (bad_stat[15:8]  !== 8'd7)) begin
            $display("FAIL bad_stat: %08h (want C4 / spdif_last=3 b1_last=7)", bad_stat);
            errors = errors + 1;
        end else begin
            $display("PASS bad_stat: %08h (spdif_cnt=%d b1_cnt=%d)",
                     bad_stat, bad_stat[7:4], bad_stat[3:0]);
        end

        if (errors == 0)
            $display("RESULT: PASS jitter_mon (nominal + latched anomaly)");
        else begin
            $display("RESULT: FAIL jitter_mon (%0d errors)", errors);
            $fatal(1, "tb_jitter_mon failed");
        end
        $finish;
    end

endmodule
