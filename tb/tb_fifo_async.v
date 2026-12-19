`timescale 1ns/1ps
module tb_fifo_async;
    localparam WIDTH=16, ADDR_W=10, N=64;
    reg wclk=0, rclk=0;
    reg wrst_n=0, rrst_n=0;
    reg wr_en=0;
    reg [WIDTH-1:0] wr_data=0;
    wire full;
    reg rd_en=0;
    wire [WIDTH-1:0] rd_data;
    wire rd_valid;
    wire empty;

    always #10 wclk = ~wclk;
    always #13 rclk = ~rclk;

    fifo_async #(.WIDTH(WIDTH), .ADDR_W(ADDR_W)) dut (
        .wclk(wclk), .wrst_n(wrst_n), .wr_en(wr_en), .wr_data(wr_data), .full(full),
        .rclk(rclk), .rrst_n(rrst_n), .rd_en(rd_en), .rd_data(rd_data),
        .rd_valid(rd_valid), .empty(empty)
    );

    integer i, errors=0;
    reg [WIDTH-1:0] got;

    initial begin
        repeat (4) @(posedge wclk);
        wrst_n <= 1;
        repeat (4) @(posedge rclk);
        rrst_n <= 1;

        for (i=0; i<N; i=i+1) begin
            @(negedge wclk);
            wr_data <= i[WIDTH-1:0];
            wr_en   <= 1;
        end
        @(negedge wclk);
        wr_en <= 0;

        repeat (8) @(posedge rclk);

        for (i=0; i<N; i=i+1) begin
            @(negedge rclk);
            while (!rd_valid) @(negedge rclk);
            rd_en <= 1;
            @(posedge rclk);
            @(negedge rclk);
            rd_en <= 0;
            got = rd_data;              // synchronous read output: popped sample
            if (got !== i[WIDTH-1:0]) begin
                $display("ERROR i=%0d got=%h expected=%h", i, got, i[WIDTH-1:0]);
                errors = errors + 1;
            end
        end

        repeat (4) @(posedge rclk);
        if (!empty) begin
            $display("ERROR FIFO not empty at end");
            errors = errors + 1;
        end

        if (errors == 0) $display("RESULT: PASS fifo_async N=%0d", N);
        else begin
            $display("RESULT: FAIL errors=%0d", errors);
            $fatal(1, "tb_fifo_async failed");
        end
        $finish;
    end
endmodule
