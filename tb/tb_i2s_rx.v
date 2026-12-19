`timescale 1ns/1ps
module tb_i2s_rx;
    localparam WIDTH=16;
    reg bclk=0, wrst_n=0;
    reg lrck=1;                 // idle high; first LRCK edge is 1 -> 0
    reg i2s_data=0;
    wire wr_en;
    wire [WIDTH-1:0] wr_data;
    wire wr_channel;

    always #5 bclk = ~bclk;

    i2s_rx #(.AUDIO_WIDTH(WIDTH), .I2S_DELAY(1)) dut (
        .bclk(bclk), .wrst_n(wrst_n), .lrck(lrck), .i2s_data(i2s_data),
        .wr_en(wr_en), .wr_data(wr_data), .wr_channel(wr_channel)
    );

    reg [WIDTH-1:0] got [0:4];
    reg got_ch [0:4];
    integer got_n=0, errors=0, bit_idx, pad_idx;

    // wr_en is registered; sample at falling edge when it is high.
    always @(negedge bclk) begin
        if (wr_en) begin
            got[got_n] = wr_data;
            got_ch[got_n] = wr_channel;
            got_n = got_n + 1;
        end
    end

    task send_slot(input ch, input [WIDTH-1:0] pat);
        begin
            @(negedge bclk);
            lrck = ch;
            i2s_data = 1'b0;        // idx 0 dummy bit for I2S_DELAY=1
            for (bit_idx=WIDTH-1; bit_idx>=0; bit_idx=bit_idx-1) begin
                @(negedge bclk);
                i2s_data = pat[bit_idx];   // idx 1..16: 16 data bits
            end
            for (pad_idx=WIDTH+1; pad_idx<32; pad_idx=pad_idx+1) begin
                @(negedge bclk);
                i2s_data = 1'b0;        // idx 17..31 padding
            end
        end
    endtask

    initial begin
        repeat (4) @(posedge bclk);
        wrst_n = 1;

        // Dummy slot to establish prev_lrck before checked slots.
        send_slot(1'b1, 16'h0000);
        send_slot(1'b0, 16'h1234);  // got[1] left
        send_slot(1'b1, 16'hABCD);  // got[2] right
        send_slot(1'b0, 16'h5A5A);  // got[3] left
        send_slot(1'b1, 16'hA5A5);  // got[4] right

        repeat (4) @(negedge bclk);

        if (got_n != 5) begin
            $display("ERROR got_n=%0d expected=5", got_n);
            errors = errors + 1;
        end

        if (got_n > 1) begin
            if (got[1] !== 16'h1234) begin $display("ERROR left0 got=%h", got[1]); errors=errors+1; end
            if (got_ch[1] !== 1'b0)   begin $display("ERROR ch0 got=%b", got_ch[1]); errors=errors+1; end
        end
        if (got_n > 2) begin
            if (got[2] !== 16'hABCD) begin $display("ERROR right1 got=%h", got[2]); errors=errors+1; end
            if (got_ch[2] !== 1'b1)  begin $display("ERROR ch1 got=%b", got_ch[2]); errors=errors+1; end
        end
        if (got_n > 3 && got[3] !== 16'h5A5A) begin $display("ERROR left2 got=%h", got[3]); errors=errors+1; end
        if (got_n > 4 && got[4] !== 16'hA5A5) begin $display("ERROR right3 got=%h", got[4]); errors=errors+1; end

        if (errors == 0)
            $display("RESULT: PASS i2s_rx known-pattern got=%0d samples=%h,%h,%h,%h",
                     got_n, got[1], got[2], got[3], got[4]);
        else begin
            $display("RESULT: FAIL errors=%0d got_n=%0d", errors, got_n);
            $fatal(1, "tb_i2s_rx failed");
        end
        $finish;
    end
endmodule
