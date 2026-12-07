`default_nettype none
`timescale 1ns / 1ps

module tb_datapath_ila;

    localparam integer DATA_W = 28;
    localparam integer DEPTH  = 4;
    localparam integer ADDR_W = 2;

    reg clk = 1'b0;
    reg reset_n = 1'b0;
    reg arm = 1'b0;
    reg capture_en = 1'b1;
    reg sample_valid = 1'b0;
    reg trigger = 1'b0;
    reg [DATA_W-1:0] data = {DATA_W{1'b0}};
    reg [ADDR_W-1:0] read_addr = {ADDR_W{1'b0}};

    wire [DATA_W*DEPTH-1:0] mem_flat;
    wire [ADDR_W-1:0] write_ptr;
    wire [31:0] sample_count;
    wire triggered;
    wire [ADDR_W-1:0] trigger_index;
    wire [DATA_W-1:0] trigger_snapshot;
    wire [DATA_W-1:0] read_data;
    wire [DATA_W-1:0] last_data;

    integer errors = 0;

    always #5 clk = ~clk;

    datapath_ila #(
        .DATA_W(DATA_W),
        .DEPTH(DEPTH),
        .ADDR_W(ADDR_W)
    ) dut (
        .clk(clk),
        .reset_n(reset_n),
        .arm(arm),
        .capture_en(capture_en),
        .sample_valid(sample_valid),
        .data(data),
        .trigger(trigger),
        .read_addr(read_addr),
        .mem_flat(mem_flat),
        .write_ptr(write_ptr),
        .sample_count(sample_count),
        .triggered(triggered),
        .trigger_index(trigger_index),
        .trigger_snapshot(trigger_snapshot),
        .read_data(read_data),
        .last_data(last_data)
    );

    task automatic check(input [8*64-1:0] name, input cond);
        begin
            if (cond) begin
                $display("ok %0s", name);
            end else begin
                $display("ERROR %0s", name);
                errors = errors + 1;
            end
        end
    endtask

    task automatic push(input [DATA_W-1:0] value, input trig);
        begin
            @(negedge clk);
            data = value;
            trigger = trig;
            sample_valid = 1'b1;
            @(posedge clk);
            #1;
            @(negedge clk);
            sample_valid = 1'b0;
            trigger = 1'b0;
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        @(negedge clk);
        reset_n = 1'b1;

        // Empty state after reset.
        check("reset write_ptr", write_ptr == {ADDR_W{1'b0}});
        check("reset sample_count", sample_count == 32'd0);
        check("reset triggered", triggered == 1'b0);
        check("reset mem", mem_flat == {DATA_W*DEPTH{1'b0}});

        // Capture four atomic snapshots; trigger on sample #2 (0x222...).
        push(28'h000_0001, 1'b0);
        check("count after 1", sample_count == 32'd1);
        check("write_ptr after 1", write_ptr == 2'd1);
        check("last after 1", last_data == 28'h000_0001);

        push(28'h155_5555, 1'b0);
        check("count after 2", sample_count == 32'd2);
        check("write_ptr after 2", write_ptr == 2'd2);

        // Trigger pulse without sample_valid still latches current data.
        @(negedge clk);
        data = 28'h1AA_AAAA;
        trigger = 1'b1;
        @(posedge clk);
        #1;
        trigger = 1'b0;
        check("triggered", triggered == 1'b1);
        check("trigger_index no-capture", trigger_index == 2'd2);
        check("trigger_snapshot no-capture", trigger_snapshot == 28'h1AA_AAAA);
        check("no capture without sample_valid", sample_count == 32'd2);

        // Fill remaining slots and verify circular readback.
        push(28'h1FF_FFFF, 1'b0);
        push(28'h012_3456, 1'b0);
        check("count after 4", sample_count == 32'd4);
        check("write_ptr wrapped", write_ptr == 2'd0);
        check("count does not reset on wrap", sample_count != 32'd0);

        read_addr = 2'd0;
        #1;
        check("mem[0]", read_data == 28'h000_0001 || read_data == 28'h012_3456);

        read_addr = 2'd1;
        #1;
        check("mem[1]", read_data == 28'h155_5555);

        read_addr = 2'd2;
        #1;
        check("mem[2]", read_data == 28'h1FF_FFFF);

        read_addr = 2'd3;
        #1;
        check("mem[3]", read_data == 28'h012_3456);

        // arm clears buffer + trigger state without reset.
        @(negedge clk);
        arm = 1'b1;
        @(posedge clk);
        #1;
        arm = 1'b0;
        check("arm clears triggered", triggered == 1'b0);
        check("arm clears count", sample_count == 32'd0);
        check("arm clears write_ptr", write_ptr == 2'd0);
        check("arm clears mem", mem_flat == {DATA_W*DEPTH{1'b0}});
        check("arm clears trigger_snapshot", trigger_snapshot == {DATA_W{1'b0}});

        // capture_en=0 blocks sample storage.
        @(negedge clk);
        capture_en = 1'b0;
        data = 28'h1EE_EEEE;
        sample_valid = 1'b1;
        @(posedge clk);
        #1;
        sample_valid = 1'b0;
        capture_en = 1'b1;
        check("capture_en blocks storage", sample_count == 32'd0);
        check("capture_en blocks last_data", last_data == {DATA_W{1'b0}});

        if (errors == 0)
            $display("RESULT: PASS datapath_ila");
        else
            $display("RESULT: FAIL datapath_ila errors=%0d", errors);
        $finish;
    end

endmodule

`default_nettype wire
