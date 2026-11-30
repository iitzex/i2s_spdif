// Self-checking testbench for i2s_to_spdif.
// Build twice with -DAUDIO_WIDTH=16 and -DAUDIO_WIDTH=24 (see Makefile).
//
// The checker is intentionally independent from the DUT: it re-encodes nothing,
// it decodes the BMC line into preamble + 28 payload bits and compares the
// recovered audio against the I2S stimulus it generated.

`timescale 1ns/1ps

`ifndef AUDIO_WIDTH
`define AUDIO_WIDTH 16
`endif
`ifndef NUM_FRAMES
`define NUM_FRAMES 200
`endif
`ifndef I2S_DELAY
`define I2S_DELAY 0
`endif

module tb;

    parameter integer WIDTH      = `AUDIO_WIDTH;
    parameter integer NUM_FRAMES = `NUM_FRAMES;
    parameter integer I2S_DELAY  = `I2S_DELAY;   // 0=left justified, 1=standard I2S

    // clk = 128 * Fs = 6.144 MHz for Fs = 48 kHz.
    localparam real CLK_HALF_NS = (1.0 / (2.0 * 128.0 * 48000.0)) * 1e9;

    reg clk = 1'b0;
    always #(CLK_HALF_NS) clk = ~clk;

    reg reset_n;
    reg bclk = 1'b0;
    reg lrck = 1'b0;
    reg i2s_data = 1'b0;
    wire spdif_out;

    // ---- I2S stimulus ----------------------------------------------------
    reg [23:0] cur_sample;
    reg [15:0] gen_frame;
    reg        gen_lr;
    reg [31:0] bcnt;            // rising BCLK edges since reset (wide: no wrap in test)

    function [23:0] sample_for(input [15:0] fr, input ch);
        reg [23:0] a;
        reg [23:0] b;
        begin
            a = ({8'd0, fr} * 24'd7) + 24'h001234;
            b = ~({8'd0, fr} * 24'd11) + 24'h000555;
            sample_for = ch ? b : a;
        end
    endfunction

    initial begin
        reset_n  = 1'b0;
        bcnt      = 6'd0;
        gen_frame = 16'd0;
        gen_lr    = 1'b0;
        cur_sample = sample_for(16'd0, 1'b0);
        i2s_data   = cur_sample[WIDTH-1];
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
    end

    always @(posedge clk) begin
        if (!reset_n)
            bclk <= 1'b0;
        else
            bclk <= ~bclk;
    end

    always @(posedge bclk) begin
        if (reset_n)
            bcnt <= bcnt + 32'd1;
    end

    // Data and LRCK change on negedge BCLK, are sampled on posedge BCLK.
    always @(negedge bclk) begin
        integer idx;
        reg new_lr;
        reg [15:0] new_frame;
        reg [23:0] next_sample;
        if (reset_n) begin
            if (bcnt != 32'd0 && bcnt[4:0] == 5'd0) begin
                // 32 bits of the current channel just finished.
                new_lr    = ~gen_lr;
                new_frame = gen_lr ? (gen_frame + 16'd1) : gen_frame;
                gen_lr    <= new_lr;
                lrck      <= new_lr;
                gen_frame <= new_frame;
                next_sample = sample_for(new_frame, new_lr);
                cur_sample  <= next_sample;
                // Standard I2S has a 1-bit delay: MSB appears one BCLK after
                // the LRCK edge.  Left-justified sources present it immediately.
                if (I2S_DELAY == 0)
                    i2s_data <= next_sample[WIDTH-1];
                else
                    i2s_data <= 1'b0;   // dummy bit after LRCK edge
            end else begin
                idx = bcnt[4:0];
                if (idx >= I2S_DELAY && idx < (I2S_DELAY + WIDTH))
                    i2s_data <= cur_sample[WIDTH-1-(idx-I2S_DELAY)];
                else
                    i2s_data <= 1'b0;
            end
        end
    end

    i2s_to_spdif #(
        .AUDIO_WIDTH(WIDTH),
        .I2S_DELAY(I2S_DELAY)
    ) dut (
        .clk(clk), .reset_n(reset_n), .bclk(bclk), .lrck(lrck),
        .i2s_data(i2s_data), .spdif_out(spdif_out)
    );

    // ---- Independent S/PDIF decoder -------------------------------------
    reg [8:0]  pre_sr9;         // [8] = last half-cell before the 8-bit window
    reg        dec_active;
    reg [6:0]  dec_half;        // 0..63; 0..7 = preamble, 8..63 = data
    reg [27:0] dec_sf;          // subframe bits 31..4
    reg        dec_state;       // level of previous half-cell
    reg [15:0] dec_frame;
    reg        dec_chan;
    reg [15:0] dec_cur_frame;
    reg        dec_cur_chan;
    integer    errors;
    integer    subframes;

    task automatic check_preamble(input [2:0] got);
        reg [2:0] expected;
        begin
            if (dec_cur_chan == 1'b0)
                expected = (dec_cur_frame % 16'd192 == 0) ? 3'd0 : 3'd1;
            else
                expected = 3'd2;
            if (got !== expected) begin
                $display("ERROR [%0t] preamble: got %0d, expected %0d (frame %0d ch %0d)",
                         $time, got, expected, dec_cur_frame, dec_cur_chan);
                errors = errors + 1;
            end
        end
    endtask

    // The 8-bit preamble shift register reaches its pattern on the same
    // negedge that carries the FIRST data half-cell.  Consume that half-cell
    // here, then continue from half index 9.
    task automatic start_decode(input [2:0] got);
        begin
            dec_cur_frame = dec_frame;
            dec_cur_chan  = dec_chan;
            check_preamble(got);
            // BMC requires a transition at every bit-cell boundary, including
            // the one into the preamble.  The preamble pattern is complemented
            // by the transmitter when the preceding line state is 1, so this
            // check covers both cases.
            if (pre_sr9[8] === pre_sr9[7]) begin
                $display("ERROR [%0t] no transition into preamble (state=%b)",
                         $time, pre_sr9[8]);
                errors = errors + 1;
            end
            if (spdif_out !== ~dec_state) begin
                $display("ERROR [%0t] first data half-cell is %b, expected %b",
                         $time, spdif_out, ~dec_state);
                errors = errors + 1;
            end
            dec_state  <= spdif_out;
            dec_active <= 1'b1;
            dec_half   <= 8'd9;
            dec_sf     <= 28'd0;
        end
    endtask

    initial begin
        pre_sr9      = 9'd0;
        dec_active   = 1'b0;
        dec_half     = 7'd0;
        dec_sf       = 28'd0;
        dec_state    = 1'b0;
        dec_frame    = 16'd0;
        dec_chan     = 1'b0;
        dec_cur_frame = 16'd0;
        dec_cur_chan  = 1'b0;
        errors       = 0;
        subframes    = 0;
    end

    always @(negedge clk) begin
        integer bit_idx;
        reg [7:0] pat;
        reg d;
        reg [23:0] expected_sample;
        reg [23:0] got_audio;

        if (!reset_n) begin
            pre_sr9 <= 9'd0;
            dec_active <= 1'b0;
            dec_half <= 7'd0;
            dec_sf <= 28'd0;
            dec_state <= 1'b0;
        end else begin
            pre_sr9 <= {pre_sr9[7:0], spdif_out};

            if (!dec_active) begin
                pat = pre_sr9[7:0];
                // A preamble must begin with a transition.  This also rejects
                // false matches made from idle 0s plus the leading bits of a
                // real preamble.  Accept both the "preceding state = 0"
                // pattern and its complement (used when state = 1).
                if (pre_sr9[8] !== pre_sr9[7]) begin
                    if (pat == 8'b11101000 || pat == 8'b00010111)
                        start_decode(3'd0);
                    else if (pat == 8'b11100010 || pat == 8'b00011101)
                        start_decode(3'd1);
                    else if (pat == 8'b11100100 || pat == 8'b00011011)
                        start_decode(3'd2);
                end
            end else begin
                // BMC rule: first half-cell of every bit differs from previous
                // state; second half-cell toggles only for data bit 1.
                if ((dec_half & 7'd1) == 7'd0) begin
                    if (spdif_out === dec_state) begin
                        $display("ERROR [%0t] missing boundary transition at half %0d",
                                 $time, dec_half);
                        errors = errors + 1;
                    end
                    dec_state <= spdif_out;
                end else begin
                    bit_idx = (dec_half - 8) >> 1;
                    d = dec_state ^ spdif_out;
                    dec_sf[bit_idx] = d;
                    if (d == 1'b0 && spdif_out !== dec_state) begin
                        $display("ERROR [%0t] mid-bit transition for data 0", $time);
                        errors = errors + 1;
                    end
                    dec_state <= spdif_out;
                end

                if (dec_half == 7'd63) begin
                    // All 28 payload bits decoded.
                    if (^dec_sf !== 1'b0) begin
                        $display("ERROR [%0t] parity not even (sf=%h)", $time, dec_sf);
                        errors = errors + 1;
                    end
                    // V and U must be zero; C carries channel status.
                    if (dec_sf[25:24] !== 2'b00) begin
                        $display("ERROR [%0t] V/U not zero (sf=%h)", $time, dec_sf);
                        errors = errors + 1;
                    end

                    expected_sample = sample_for(dec_cur_frame, dec_cur_chan);
                    if (WIDTH == 16)
                        got_audio = {8'd0, dec_sf[23:8]};
                    else
                        got_audio = dec_sf[23:0];
                    if (got_audio[WIDTH-1:0] !== expected_sample[WIDTH-1:0]) begin
                        $display("ERROR [%0t] audio frame %0d ch %0d: got %h expected %h",
                                 $time, dec_cur_frame, dec_cur_chan,
                                 got_audio[WIDTH-1:0], expected_sample[WIDTH-1:0]);
                        errors = errors + 1;
                    end
                    subframes = subframes + 1;
                    if (dec_cur_chan == 1'b1) begin
                        dec_frame <= dec_frame + 16'd1;
                        dec_chan  <= 1'b0;
                    end else begin
                        dec_chan  <= 1'b1;
                    end
                    dec_active <= 1'b0;

                    if (dec_cur_frame == NUM_FRAMES - 1 && dec_cur_chan == 1'b1) begin
                        if (errors == 0)
                            $display("RESULT: PASS - width=%0d, frames=%0d, subframes=%0d, preamble/audio/parity/BMC all OK",
                                     WIDTH, NUM_FRAMES, subframes);
                        else
                            $display("RESULT: FAIL - width=%0d, errors=%0d", WIDTH, errors);
                        $finish;
                    end
                end else begin
                    dec_half <= dec_half + 7'd1;
                end
            end
        end
    end

`ifdef DEBUG
    reg my_prev_lr = 1'b0;
    always @(posedge clk) begin
        if (reset_n && dut.lrck !== my_prev_lr)
            $display("HANDOFF t=%0t lr=%b pp=%0d pt=%0d sfp=%h fc=%0d cbit=%0d",
                     $time, dut.lrck, dut.pre_pending, dut.pre_tx, dut.sf_pending,
                     dut.frame_cnt, dut.chan_bit);
        my_prev_lr <= dut.lrck;
    end

    initial begin
        integer dbg;
        dbg = 0;
        $dumpfile("debug.vcd");
        $dumpvars(0, tb);
        for (dbg = 0; dbg < 160; dbg = dbg + 1) begin
            @(negedge clk);
            $display("DBG t=%0t out=%b lr=%b plr=%b cbit=%0d fc=%0d pp=%0d pt=%0d inv=%b sfp=%h txcnt=%0d dhalf=%0d",
                     $time, spdif_out, dut.lrck, dut.prev_lrck, dut.chan_bit,
                     dut.frame_cnt, dut.pre_pending, dut.pre_tx, dut.pre_inv,
                     dut.sf_pending, dut.tx_cnt, dec_half);
        end
    end
`endif

    initial begin
        #(10_000_000);   // 10 ms; 200 frames @ 48 kHz needs about 4.17 ms
        $display("RESULT: FAIL - timeout (width=%0d, subframes=%0d, errors=%0d)",
                 WIDTH, subframes, errors);
        $finish;
    end

`ifdef DEBUG
    // JTAG debug probe channels (8 x 32 bits = 256 bits total)
    // Connect key internal signals for observation via DirtyJTAG ER1/ER2.
    wire [255:0] probes;
    assign probes = {
        dut.spdif_out,          // ch0: SPDIF output (BMC encoded)
        dut.tx_cnt,             // ch1: BMC half-cell counter (0..63)
        dut.frame_cnt,          // ch2: Audio frame counter (0..191)
        dut.pre_pending,        // ch3: Preamble pattern selector (0=Z,1=X,2=Y)
        dut.line_state,         // ch4: Last driven half-cell level
        dut.chan_bit,           // ch5: Bit index within audio slot (0..31)
        32'd0,                  // ch6: reserved
        32'd0                   // ch7: reserved
    };
`endif

endmodule
