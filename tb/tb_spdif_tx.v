`timescale 1ns/1ps
module tb_spdif_tx;
    reg clk=0, rx_clk=0;
    reg reset_n=0;
    reg sample_valid=0;
    reg [15:0] sample_in=16'h1234;
    wire sample_pop;
    wire spdif_out;

    // S/PDIF half-cell = clk; checker clock = 4x half-cell.
    always #4 clk = ~clk;
    always #1 rx_clk = ~rx_clk;

    spdif_tx dut (
        .clk(clk), .reset_n(reset_n),
        .sample_valid(sample_valid), .sample_in(sample_in),
        .sample_pop(sample_pop), .spdif_out(spdif_out), .dbg_out_clip(),
        .dbg_packed_sample()
    );

    wire [23:0] rx_sample;
    wire rx_valid;
    wire [2:0] rx_pre;
    wire rx_lock;

    spdif_rx_probe rx (
        .clk(rx_clk), .reset_n(reset_n), .din(spdif_out),
        .sample(rx_sample), .valid(rx_valid), .pre(rx_pre), .lock(rx_lock)
    );

    integer got=0, errors=0, pops=0;

    always @(posedge clk) if (sample_pop) pops = pops + 1;

    always @(posedge rx_clk) begin
        if (rx_valid && rx_lock) begin
            got = got + 1;
            if (rx_sample[23:8] !== 16'h1234) begin
                $display("ERROR got=%h expected=00123400", rx_sample);
                errors = errors + 1;
            end
            if (got >= 8) begin
                if (pops < 4) begin
                    $display("ERROR pops=%0d expected>=4", pops);
                    errors = errors + 1;
                end
                if (errors == 0)
                    $display("RESULT: PASS spdif_tx got=%0d pops=%0d sample=%h", got, pops, rx_sample);
                else begin
                    $display("RESULT: FAIL errors=%0d", errors);
                    $fatal(1, "tb_spdif_tx failed");
                end
                $finish;
            end
        end
    end

    initial begin
        repeat (8) @(posedge clk);
        reset_n <= 1;
        sample_valid <= 1;
        // Watchdog.
        repeat (5000) @(posedge clk);
        $display("RESULT: FAIL timeout got=%0d pops=%0d", got, pops);
        $fatal(1, "tb_spdif_tx failed");
    end
endmodule
