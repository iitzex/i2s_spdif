`timescale 1ns / 1ps
`default_nettype none

module tb_i2s_activity_led;

    localparam DECAY_BITS = 4;

    reg core_clk = 1'b0;
    reg sample_clk = 1'b0;
    reg reset_n = 1'b0;
    reg sample_reset_n = 1'b0;
    reg sample_valid = 1'b0;
    reg [15:0] sample = 16'd0;
    wire led_n;

    always #5 core_clk = ~core_clk;
    always #7 sample_clk = ~sample_clk;

    i2s_activity_led #(.DECAY_BITS(DECAY_BITS)) dut (
        .core_clk(core_clk),
        .reset_n(reset_n),
        .sample_clk(sample_clk),
        .sample_reset_n(sample_reset_n),
        .sample_valid(sample_valid),
        .sample(sample),
        .led_n(led_n)
    );

    task send_sample(input [15:0] value);
        begin
            @(negedge sample_clk);
            sample = value;
            sample_valid = 1'b1;
            @(negedge sample_clk);
            sample_valid = 1'b0;
            repeat (8) @(posedge core_clk);
        end
    endtask

    integer errors = 0;
    integer i;

    initial begin
        repeat (4) @(posedge core_clk);
        reset_n = 1'b1;
        sample_reset_n = 1'b1;

        send_sample(16'h0000);
        if (dut.led_level != 8'd4) begin
            $display("ERROR silent sample should show activity floor: %0d", dut.led_level);
            errors = errors + 1;
        end

        send_sample(16'h2000);
        if (dut.led_level != 8'd20) begin
            $display("ERROR quarter-scale sample should map to level 20: %0d",
                     dut.led_level);
            errors = errors + 1;
        end

        send_sample(16'h4000);
        if (dut.led_level != 8'd68) begin
            $display("ERROR half-scale sample should map to level 68: %0d",
                     dut.led_level);
            errors = errors + 1;
        end

        send_sample(16'h8000);
        if (dut.led_level != 8'hff) begin
            $display("ERROR negative full-scale sample should saturate: %0d", dut.led_level);
            errors = errors + 1;
        end

        wait (dut.pwm_count == 8'd0);
        #1;
        if (led_n !== 1'b0) begin
            $display("ERROR active-low LED PWM should turn on at counter zero");
            errors = errors + 1;
        end

        send_sample(16'h0000);
        repeat (40) @(posedge core_clk);
        if (dut.led_level >= 8'hff || dut.led_level == 8'd0) begin
            $display("ERROR level should decay gradually after loud sample: %0d",
                     dut.led_level);
            errors = errors + 1;
        end

        repeat (5000) @(posedge core_clk);
        if (dut.led_level != 8'd0) begin
            $display("ERROR level should fade out without new samples: %0d",
                     dut.led_level);
            errors = errors + 1;
        end

        for (i = 0; i < 30; i = i + 1)
            send_sample(16'h0000);
        if (dut.led_level != 8'd4) begin
            $display("ERROR quiet incoming samples should settle at floor: %0d",
                     dut.led_level);
            errors = errors + 1;
        end

        repeat (300) @(posedge core_clk);
        if (dut.led_level != 8'd0 || led_n !== 1'b1) begin
            $display("ERROR LED should fade off without new samples: level=%0d led_n=%b",
                     dut.led_level, led_n);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("RESULT: PASS tb_i2s_activity_led (sample level, polarity, attack and decay)");
        else begin
            $display("RESULT: FAIL tb_i2s_activity_led errors=%0d", errors);
            $fatal(1, "tb_i2s_activity_led failed");
        end
        $finish;
    end

    initial begin
        repeat (10000) @(posedge core_clk);
        $display("RESULT: FAIL tb_i2s_activity_led timeout");
        $finish;
    end

endmodule
`default_nettype wire
