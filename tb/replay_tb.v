// Replay I2S frames through the board audio path and dump a VCD.
//
// The board path applies PEQ and gain, so this bench checks S/PDIF framing,
// BMC transitions, parity, V/U, and channel preambles rather than comparing
// payload bits against unprocessed input samples.
//
// Vector format: one frame per line, two 24-bit hex values (left, right).
// The board's 16-bit input mode uses the low 16 bits of each value.
//
// Plusargs:
//   +vectors=<file>        optional input vectors
//   +frames=N              input frame count (default `NUM_FRAMES)
//   +trigger=error|frame|none (default error)
//   +trigger_frame=N       output frame index (default frames/2)
//   +post=N                decoded frames after trigger (default 4)
//   +vcd=<file>             VCD path (default replay.vcd)
`timescale 1ns/1ps

`ifndef NUM_FRAMES
`define NUM_FRAMES 200
`endif
`ifndef MAX_FRAMES
`define MAX_FRAMES 8192
`endif

module replay_tb;
    localparam integer MAX_FRAMES = `MAX_FRAMES;
    localparam [2:0] PRE_Z = 3'd0, PRE_X = 3'd1, PRE_Y = 3'd2;

    reg core_clk = 1'b0;
    reg bclk = 1'b0;
    reg reset_n = 1'b0;
    reg lrck = 1'b1;
    reg i2s_data = 1'b0;
    reg clk25 = 1'b0;
    always #8 core_clk = ~core_clk;
    always #16 bclk = ~bclk;
    always #20 clk25 = ~clk25;

    reg [23:0] vec_left [0:MAX_FRAMES-1];
    reg [23:0] vec_right [0:MAX_FRAMES-1];
    integer num_frames = `NUM_FRAMES;
    integer trigger_frame = -1;
    integer post_frames = 4;
    integer frames_after_trigger = 0;
    reg [1023:0] vec_file = "";
    reg [1023:0] vcd_file = "";
    reg [1023:0] trig_arg = "";
    integer i, fd, cnt;

    wire spdif_out;
    wire [10:0] fifo_level;
    wire [7:0] dbg_core;
    i2s_spdif_fifo #(
        .AUDIO_WIDTH(16),
        .I2S_DELAY(1),
        .FIFO_ADDR_W(10),
        .VOLUME_GAIN_Q8(224)
    ) dut (
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0), 
        .core_reset_n(reset_n),
        .clk25(clk25),
        .bclk(bclk),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .spdif_out(spdif_out),
        .fifo_full(),
        .fifo_empty(),
        .fifo_rd_valid(),
        .dbg_bclk(),
        .dbg_core(dbg_core),
        .dbg_packed_sample(),
        .dbg_peq_clip(),
        .dbg_fifo_level(fifo_level),
        .dbg_fifo_min(),
        .dbg_fifo_max()
    );

    wire dec_clk = ~core_clk;
    wire [27:0] dec_sf;
    wire [2:0] dec_pre;
    wire dec_valid, dec_pre_start;
    wire [6:0] dec_half;
    wire dec_err_first, dec_err_boundary, dec_err_parity, dec_err_vu;
    bmc_check #(.OVERSAMPLE(0)) bmc (
        .clk(dec_clk),
        .reset_n(reset_n),
        .din(spdif_out),
        .sf(dec_sf),
        .pre(dec_pre),
        .valid(dec_valid),
        .pre_start(dec_pre_start),
        .half(dec_half),
        .err_first_data(dec_err_first),
        .err_boundary(dec_err_boundary),
        .err_parity(dec_err_parity),
        .err_vu(dec_err_vu)
    );

    integer errors = 0;
    integer subframes = 0;
    integer post_source_subframes = 0;
    integer output_frame = 0;
    integer trigger_time = 0;
    integer trigger_at_frame = 0;
    integer trig_fd;
    reg trigger_seen = 1'b0;
    reg source_done = 1'b0;
    reg finished = 1'b0;
    reg previous_right = 1'b0;
    reg previous_valid = 1'b0;

    initial begin
        void'($value$plusargs("vectors=%s", vec_file));
        void'($value$plusargs("frames=%d", num_frames));
        void'($value$plusargs("trigger=%s", trig_arg));
        void'($value$plusargs("trigger_frame=%d", trigger_frame));
        void'($value$plusargs("post=%d", post_frames));

        if (trig_arg == "")
            trig_arg = "error";
        if (trigger_frame < 0)
            trigger_frame = num_frames / 2;
        if (num_frames < 20 || num_frames > MAX_FRAMES) begin
            $display("ERROR frames=%0d out of range 20..%0d", num_frames, MAX_FRAMES);
            $finish;
        end
        if (trig_arg != "error" && trig_arg != "frame" && trig_arg != "none") begin
            $display("ERROR unsupported trigger: %0s", trig_arg);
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
                    $display("ERROR vector line %0d: expected 2 samples, got %0d",
                             i + 1, cnt);
                    $fclose(fd);
                    $finish;
                end
            end
            $fclose(fd);
        end else begin
            for (i = 0; i < num_frames; i = i + 1) begin
                vec_left[i]  = ({8'd0, i[15:0]} * 24'd7) + 24'h001234;
                vec_right[i] = ~({8'd0, i[15:0]} * 24'd11) + 24'h000555;
            end
        end

        if ($value$plusargs("vcd=%s", vcd_file))
            $dumpfile(vcd_file);
        else
            $dumpfile("replay.vcd");
        $dumpvars(0, core_clk, bclk, reset_n, lrck, i2s_data, spdif_out);
        $dumpvars(0, dut);
        $display("REPLAY board-path frames=%0d trigger=%0s", num_frames, trig_arg);
    end

    task automatic send_slot(input reg ch, input reg [15:0] sample);
        integer bit_idx, pad_idx;
        begin
            @(negedge bclk);
            lrck = ch;
            i2s_data = 1'b0; // Standard I2S delay bit.
            for (bit_idx = 15; bit_idx >= 0; bit_idx = bit_idx - 1) begin
                @(negedge bclk);
                i2s_data = sample[bit_idx];
            end
            for (pad_idx = 17; pad_idx < 32; pad_idx = pad_idx + 1) begin
                @(negedge bclk);
                i2s_data = 1'b0;
            end
        end
    endtask

    initial begin
        repeat (8) @(posedge core_clk);
        reset_n = 1'b1;
        repeat (4) @(posedge bclk);
        send_slot(1'b1, 16'd0); // Establish the initial LRCK state.
        for (i = 0; i < num_frames; i = i + 1) begin
            send_slot(1'b0, vec_left[i][15:0]);
            send_slot(1'b1, vec_right[i][15:0]);
        end
        source_done = 1'b1;
    end

    always @(posedge core_clk) begin
        integer errors_before;
        reg current_right;
        errors_before = errors;

        if (reset_n) begin
            if (dec_err_first) begin
                $display("ERROR BMC first data half-cell lacks a transition");
                errors = errors + 1;
            end
            if (dec_err_boundary) begin
                $display("ERROR BMC boundary transition missing at half %0d", dec_half);
                errors = errors + 1;
            end
            if (dec_err_parity) begin
                $display("ERROR S/PDIF parity is not even");
                errors = errors + 1;
            end
            if (dec_err_vu) begin
                $display("ERROR S/PDIF V/U bits are not zero");
                errors = errors + 1;
            end
            if (!trigger_seen && trig_arg == "error" && errors > errors_before) begin
                trigger_seen = 1'b1;
                trigger_time = $time;
                trigger_at_frame = output_frame;
                $display("TRIGGER t=%0t reason=error frame=%0d",
                         $time, output_frame);
            end

            if (dec_valid) begin
                current_right = (dec_pre == PRE_Y);
                if (dec_pre > PRE_Y) begin
                    $display("ERROR invalid preamble %0d", dec_pre);
                    errors = errors + 1;
                end
                if (subframes >= 64 && !source_done && previous_valid &&
                    current_right == previous_right) begin
                    $display("ERROR repeated channel preamble %0d", dec_pre);
                    errors = errors + 1;
                end
                previous_right = current_right;
                previous_valid = 1'b1;
                subframes = subframes + 1;
                if (source_done)
                    post_source_subframes = post_source_subframes + 1;

                if (!trigger_seen && trig_arg == "frame" &&
                    !current_right && output_frame == trigger_frame) begin
                    trigger_seen = 1'b1;
                    trigger_time = $time;
                    trigger_at_frame = output_frame;
                    $display("TRIGGER t=%0t reason=frame frame=%0d",
                             $time, output_frame);
                end
                if (current_right)
                    output_frame = output_frame + 1;

                if (trigger_seen && current_right) begin
                    frames_after_trigger = frames_after_trigger + 1;
                end
            end
        end
    end

    initial begin
        trig_fd = $fopen("replay_trigger.txt", "w");
        wait ((trigger_seen && frames_after_trigger >= post_frames) ||
              (source_done && post_source_subframes >= 8));
        repeat (128) @(posedge core_clk);
        finished = 1'b1;
        if (trigger_seen)
            $fdisplay(trig_fd, "trigger=%0s time=%0t frame=%0d",
                      trig_arg, trigger_time, trigger_at_frame);
        else
            $fdisplay(trig_fd, "trigger=none time=0 frame=-1");
        $fclose(trig_fd);
        if (errors == 0)
            $display("RESULT: PASS - board-path replay subframes=%0d", subframes);
        else
            $display("RESULT: FAIL - board-path replay errors=%0d", errors);
        $dumpoff;
        $finish;
    end

    initial begin
        #(20_000_000);
        if (!finished) begin
            $display("RESULT: FAIL - timeout (subframes=%0d errors=%0d)",
                     subframes, errors);
            $finish;
        end
    end
endmodule
