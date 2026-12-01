// Replay testbench with VCD for I2S -> S/PDIF debug.
// ---------------------------------------------------------------------------
// Unlike tb.v (fixed generated pattern), this bench can replay real I2S audio
// frames from a text file and dump every internal DUT signal to a VCD, so an
// event can be inspected before/after without changing RTL or rebuilding a
// bitstream.
//
// Vector format: one audio frame per line, two 24-bit hex values:
//     <left_sample> <right_sample>
//   00001234 00005678
// Plain hex digits only (no 0x, no comments). Values are right-aligned in 24
// bits; AUDIO_WIDTH selects how many LSBs are actually driven on I2S.
//
// Runtime plusargs (all optional):
//   +vectors=<file>        frame list; without it an internal pattern is used
//   +frames=N              number of frames (default `NUM_FRAMES)
//   +trigger=error|frame|none   trigger source (default error)
//   +trigger_frame=N       frame index for trigger=frame (default frames/2)
//   +post=N                frames to keep simulating after trigger (default 4)
//   +inject_frame=N        flip one expected LSB in frame N (exercise error trigger)
//
// Outputs:
//   replay.vcd             full waveform (stimulus + complete DUT hierarchy)
//   replay_trigger.txt     trigger time/frame, for seeking in the VCD
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

`ifndef AUDIO_WIDTH
`define AUDIO_WIDTH 16
`endif
`ifndef I2S_DELAY
`define I2S_DELAY 1
`endif
`ifndef NUM_FRAMES
`define NUM_FRAMES 200
`endif
`ifndef MAX_FRAMES
`define MAX_FRAMES 8192
`endif

module replay_tb;

    parameter integer WIDTH      = `AUDIO_WIDTH;
    parameter integer I2S_DELAY  = `I2S_DELAY;
    parameter integer MAX_FRAMES = `MAX_FRAMES;

    // clk = 128 * Fs = 6.144 MHz for Fs = 48 kHz (same as tb.v).
    localparam real CLK_HALF_NS = (1.0 / (2.0 * 128.0 * 48000.0)) * 1e9;

    reg clk = 1'b0;
    always #(CLK_HALF_NS) clk = ~clk;

    reg reset_n = 1'b0;
    reg bclk = 1'b0;
    reg lrck = 1'b0;
    reg i2s_data = 1'b0;
    wire spdif_out;

    // ---- Replay vectors ---------------------------------------------------
    reg [23:0] vec_left  [0:MAX_FRAMES-1];
    reg [23:0] vec_right [0:MAX_FRAMES-1];
    integer num_frames = `NUM_FRAMES;
    integer trigger_frame = -1;
    integer inject_frame = -1;
    integer post_frames = 4;
    integer frames_after_trigger = 0;

    reg [1023:0] vec_file = "";
    reg [1023:0] vcd_file = "";
    reg [1023:0] trig_arg = "";

    integer i, fd, cnt;

    initial begin
        void'($value$plusargs("vectors=%s", vec_file));
        void'($value$plusargs("frames=%d", num_frames));
        void'($value$plusargs("trigger=%s", trig_arg));
        void'($value$plusargs("trigger_frame=%d", trigger_frame));
        void'($value$plusargs("inject_frame=%d", inject_frame));
        void'($value$plusargs("post=%d", post_frames));

        if (trig_arg == "")
            trig_arg = "error";
        if (trigger_frame < 0)
            trigger_frame = num_frames / 2;
        if (num_frames < 1 || num_frames > MAX_FRAMES) begin
            $display("ERROR frames=%0d out of range 1..%0d", num_frames, MAX_FRAMES);
            $finish;
        end

        if (vec_file != "") begin
            fd = $fopen(vec_file, "r");
            if (fd == 0) begin
                $display("ERROR cannot open vector file: %0s", vec_file);
                $finish;
            end
            for (i = 0; i < num_frames; i = i + 1) begin
                cnt = $fscanf(fd, "%h %h", vec_left[i], vec_right[i]);
                if (cnt != 2) begin
                    $display("ERROR vector line %0d: expected 2 hex samples, got %0d",
                             i + 1, cnt);
                    $fclose(fd);
                    $finish;
                end
            end
            $fclose(fd);
            $display("REPLAY vectors=%0s frames=%0d width=%0d delay=%0d",
                     vec_file, num_frames, WIDTH, I2S_DELAY);
        end else begin
            for (i = 0; i < num_frames; i = i + 1) begin
                vec_left[i]  = ({8'd0, i[15:0]} * 24'd7) + 24'h001234;
                vec_right[i] = ~({8'd0, i[15:0]} * 24'd11) + 24'h000555;
            end
            $display("REPLAY internal pattern frames=%0d width=%0d delay=%0d",
                     num_frames, WIDTH, I2S_DELAY);
        end

        if ($value$plusargs("vcd=%s", vcd_file))
            $dumpfile(vcd_file);
        else
            $dumpfile("replay.vcd");
        $dumpvars(0, clk, reset_n, bclk, lrck, i2s_data, spdif_out);
        $dumpvars(0, dut);
    end

    // ---- I2S stimulus (identical timing model to tb.v) --------------------
    reg [23:0] cur_sample;
    reg [15:0] gen_frame = 16'd0;
    reg        gen_lr = 1'b0;
    reg [31:0] bcnt = 32'd0;

    initial begin
        cur_sample = vec_left[0];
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

    always @(negedge bclk) begin
        integer idx;
        reg new_lr;
        reg [15:0] new_frame;
        reg [23:0] next_sample;
        if (reset_n) begin
            if (bcnt != 32'd0 && bcnt[4:0] == 5'd0) begin
                new_lr    = ~gen_lr;
                new_frame = gen_lr ? (gen_frame + 16'd1) : gen_frame;
                gen_lr    <= new_lr;
                lrck      <= new_lr;
                gen_frame <= new_frame;
                next_sample = new_lr ? vec_right[new_frame] : vec_left[new_frame];
                cur_sample  <= next_sample;
                if (I2S_DELAY == 0)
                    i2s_data <= next_sample[WIDTH-1];
                else
                    i2s_data <= 1'b0;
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

    // ---- Independent S/PDIF decoder (shared test-only bmc_check) -----------
    wire dec_clk = ~clk;
    wire [27:0] dec_sf;
    wire [2:0]  dec_pre;
    wire        dec_valid, dec_pre_start;
    wire [6:0]  dec_half;
    wire        dec_err_first, dec_err_boundary, dec_err_parity, dec_err_vu;

    bmc_check #(.OVERSAMPLE(0)) u_dec (
        .clk(dec_clk), .reset_n(reset_n), .din(spdif_out),
        .sf(dec_sf), .pre(dec_pre), .valid(dec_valid),
        .pre_start(dec_pre_start), .half(dec_half),
        .err_first_data(dec_err_first), .err_boundary(dec_err_boundary),
        .err_parity(dec_err_parity), .err_vu(dec_err_vu)
    );

    reg [15:0] dec_frame = 16'd0;
    reg [15:0] dec_chan  = 16'd0;
    reg [15:0] dec_cur_frame = 16'd0;
    reg        dec_cur_chan  = 1'b0;
    integer errors = 0;
    integer subframes = 0;
    reg trigger_seen = 0;
    integer trigger_time = 0;
    integer trigger_at_frame = 0;
    reg finished = 0;
    integer trig_fd;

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

    initial begin
        trig_fd = $fopen("replay_trigger.txt", "w");
    end

    // bmc_check outputs are registered on dec_clk (= negedge clk), so inspect
    // them on the following posedge clk.
    always @(posedge clk) begin
        integer errors_before;
        reg [23:0] expected_sample;
        reg [23:0] got_audio;

        errors_before = errors;
        if (dec_err_first) begin
            $display("ERROR [%0t] first data half-cell follows same state", $time);
            errors = errors + 1;
        end
        if (dec_err_boundary) begin
            $display("ERROR [%0t] missing boundary transition at half %0d",
                     $time, dec_half);
            errors = errors + 1;
        end
        if (dec_pre_start) begin
            dec_cur_frame = dec_frame;
            dec_cur_chan  = dec_chan;
        end
        if (dec_valid) begin
            check_preamble(dec_pre);
            if (dec_err_parity) begin
                $display("ERROR [%0t] parity not even (sf=%h)", $time, dec_sf);
                errors = errors + 1;
            end
            if (dec_err_vu) begin
                $display("ERROR [%0t] V/U not zero (sf=%h)", $time, dec_sf);
                errors = errors + 1;
            end

            expected_sample = dec_cur_chan ?
                              vec_right[dec_cur_frame] : vec_left[dec_cur_frame];
            if (dec_cur_frame == inject_frame && dec_cur_chan == 1'b0)
                expected_sample[0] = ~expected_sample[0];   // fault injection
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

            // ---- Trigger bookkeeping --------------------------------------
            if (!trigger_seen) begin
                if (trig_arg == "error" && errors > errors_before) begin
                    trigger_seen = 1;
                    trigger_time = $time;
                    trigger_at_frame = dec_cur_frame;
                    $display("TRIGGER t=%0t reason=error frame=%0d ch=%0d",
                             $time, dec_cur_frame, dec_cur_chan);
                end else if (trig_arg == "frame" &&
                             dec_cur_frame == trigger_frame &&
                             dec_cur_chan == 1'b0) begin
                    trigger_seen = 1;
                    trigger_time = $time;
                    trigger_at_frame = dec_cur_frame;
                    $display("TRIGGER t=%0t reason=frame frame=%0d",
                             $time, dec_cur_frame);
                end
            end else if (dec_cur_chan == 1'b1) begin
                frames_after_trigger = frames_after_trigger + 1;
            end

            if (dec_cur_chan == 1'b1) begin
                dec_frame = dec_frame + 16'd1;
                dec_chan  = 16'd0;
            end else begin
                dec_chan  = 16'd1;
            end

            if (!finished &&
                ((dec_cur_frame == num_frames - 1 && dec_cur_chan == 1'b1) ||
                 (trigger_seen && frames_after_trigger >= post_frames))) begin
                finished = 1;
                if (trigger_seen)
                    $fdisplay(trig_fd, "trigger=%0s time=%0t frame=%0d",
                              trig_arg, trigger_time, trigger_at_frame);
                else
                    $fdisplay(trig_fd, "trigger=none time=0 frame=-1");
                $fclose(trig_fd);
                if (errors == 0)
                    $display("RESULT: PASS - frames=%0d subframes=%0d, replay=%0s",
                             num_frames, subframes,
                             (vec_file == "") ? "pattern" : "file");
                else
                    $display("RESULT: FAIL - frames=%0d errors=%0d trigger=%0s",
                             num_frames, errors,
                             trigger_seen ? "yes" : "no");
                $dumpoff;
                $finish;
            end
        end
    end

    initial begin
        #(10_000_000);   // 10 ms; 200 frames @ 48 kHz needs about 4.17 ms
        if (!finished) begin
            $fdisplay(trig_fd, "trigger=timeout time=0 frame=-1");
            $fclose(trig_fd);
        end
        $display("RESULT: FAIL - timeout (frames=%0d subframes=%0d errors=%0d)",
                 num_frames, subframes, errors);
        $finish;
    end

endmodule
