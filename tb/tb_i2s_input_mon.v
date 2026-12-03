// Unit testbench for i2s_input_mon.
//
// Covers the four extracted BCLK-domain statistics: positive peak, full-scale
// clip count, FIFO-full drop count (saturating) and implausible-jump count.
//
// Build/run manually:
//   iverilog -g2012 -o out/tb_i2s_input_mon tb/tb_i2s_input_mon.v \
//       rtl/i2s_input_mon.v
//   vvp out/tb_i2s_input_mon
// or `make sim_path`.

`timescale 1ns/1ps
`default_nettype none

module tb_i2s_input_mon;
    reg               bclk = 1'b0;
    reg               reset_n = 1'b0;
    reg               wr_en = 1'b0;
    reg  signed [15:0] sample = 16'sd0;
    reg               fifo_full = 1'b0;
    wire [15:0]       peak_pos;
    wire [3:0]        clip_sat;
    wire [3:0]        drop_sat;
    wire [3:0]        jump_sat;

    always #5 bclk = ~bclk;

    i2s_input_mon dut (
        .bclk(bclk),
        .reset_n(reset_n),
        .wr_en(wr_en),
        .sample(sample),
        .fifo_full(fifo_full),
        .peak_pos(peak_pos),
        .clip_sat(clip_sat),
        .drop_sat(drop_sat),
        .jump_sat(jump_sat)
    );

    integer errors = 0;
    integer i;

    task automatic push(input signed [15:0] x);
        begin
            @(negedge bclk);
            sample = x;
            wr_en  = 1'b1;
            @(posedge bclk);
            @(negedge bclk);
            wr_en  = 1'b0;
            @(posedge bclk);
            #1;
        end
    endtask

    task automatic check(input [255:0] name, input integer got, input integer exp);
        begin
            if (got !== exp) begin
                $display("ERROR %0s: got %0d expected %0d", name, got, exp);
                errors = errors + 1;
            end else begin
                $display("ok    %0s = %0d", name, got);
            end
        end
    endtask

    initial begin
        repeat (3) @(posedge bclk);
        @(negedge bclk);
        reset_n = 1'b1;
        @(posedge bclk);
        #1;

        // No write strobe: nothing may change.
        sample = 16'sd1234;
        wr_en  = 1'b0;
        repeat (3) @(posedge bclk);
        #1;
        check("idle peak", peak_pos, 16'h8000);
        check("idle clip", clip_sat, 0);
        check("idle drop", drop_sat, 0);
        check("idle jump", jump_sat, 0);

        // Positive peak tracks the maximum, negative samples do not lower it.
        push(16'sd1000);   check("peak +1000", peak_pos, 1000);
        push(16'sd2000);   check("peak +2000", peak_pos, 2000);
        push(-16'sd5000);  check("peak after -5000", peak_pos, 2000);

        // Full-scale samples saturate the clip counter.
        push(16'sd32767);  check("clip +FS", clip_sat, 1);
        push(-16'sd32768); check("clip -FS", clip_sat, 2);

        // Both full-scale steps are > 60000 apart.
        check("jump -FS step", jump_sat, 1);
        push(16'sd32767);  check("jump +FS step", jump_sat, 2);
        check("clip third FS", clip_sat, 3);

        // fifo_full alone must not count without a write strobe.
        fifo_full = 1'b1;
        wr_en     = 1'b0;
        repeat (3) @(posedge bclk);
        #1;
        check("drop without wr_en", drop_sat, 0);

        // Every refused write increments until saturation at 15.
        for (i = 0; i < 20; i = i + 1)
            push(16'sd0);
        check("drop saturates", drop_sat, 15);
        check("peak unchanged", peak_pos, 16'sd32767);
        check("clip unchanged", clip_sat, 3);
        check("jump unchanged", jump_sat, 2);

        if (errors == 0)
            $display("RESULT: PASS i2s_input_mon (peak/clip/drop/jump)");
        else
            $display("RESULT: FAIL i2s_input_mon errors=%0d", errors);
        $finish;
    end
endmodule
