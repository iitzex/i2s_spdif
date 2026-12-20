// tb_ecp5_jtagg_ila: integration test. Captures a window in the BRAM ILA,
// then reads it back over the JTAGG ER1/ER2 protocol: ILA_STATUS (rewind),
// one long ER1 scan on ILA_DATA (burst), ILA_STATUS2 (trig_offset).
`timescale 1ns / 1ps

module tb_ecp5_jtagg_ila;
    // Sample clock domain
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg        reset_n = 1'b0;
    reg        sample_valid = 1'b0;
    reg [31:0] sample_data = 32'd0;
    reg        trigger = 1'b0;
    reg        trig_alt = 1'b0;
    wire       ila_triggered, ila_frozen;

    wire [63:0] probes = {32'hBEEF_0001, 32'hCAFE_0000};

    ecp5_jtagg_ila #(.CHANNELS(2), .DEPTH(16), .POST_LEN(4), .PRE_MIN(4)) dut (
        .probes(probes), .clk(clk), .reset_n(reset_n), .arm(1'b0),
        .capture_en(1'b1), .sample_valid(sample_valid),
        .sample_data(sample_data), .trigger(trigger), .trig_alt(trig_alt),
        .ila_triggered(ila_triggered), .ila_frozen(ila_frozen)
    );

`define JTAG_DUT dut.u_debug
`include "jtag_tap_model.vh"

    task push(input [31:0] v);
        begin
            @(negedge clk); sample_data = v; sample_valid = 1'b1;
            @(negedge clk); sample_valid = 1'b0;
        end
    endtask

    task select_ch(input [7:0] ch);
        begin
            ir_load(IR_ER2);
            dr_write8(8'h80 | ch);
            ir_load(IR_ER1);
        end
    endtask

    // One long ER1 scan of nwords*32 bits; check each word.
    task dr_burst_check(input integer base, input integer nwords);
        integer w, k;
        reg [31:0] v;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge
            for (w = 0; w < nwords; w = w + 1) begin
                v[0] = `JTAG_DUT.jtto1;
                for (k = 1; k < 32; k = k + 1) begin
                    tck((w == nwords-1) && (k == 31), 1'b0);
                    v[k] = `JTAG_DUT.jtto1;
                end
                expect32(v, (base + w), "burst word");
                if (w != nwords-1) tck(1'b0, 1'b0);  // first bit of next word
            end
            tck(1'b1, 1'b0);  // Update-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    reg [31:0] v32;
    reg [7:0]  v8;
    integer i;

    initial begin
        // ---- capture: 4 pre (100..103), trigger, 4 post (104..107) --------
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        for (i = 100; i < 104; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 104; i < 108; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL ILA not frozen after post window");
        end

        // ---- JTAG readout --------------------------------------------------
        tap_reset();
        #(2 * HALF);

        select_ch(8'd0);
        dr_read32(v32);
        expect32(v32, 32'hCAFE_0000, "user probe ch0");

        select_ch(8'd2);                       // ILA_STATUS
        dr_read32(v32);
        expect32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, 16'd8}, "ILA_STATUS frozen len=8");

        select_ch(8'd4);                       // ILA_STATUS2
        dr_read32(v32);
        expect32(v32, {8'hA7, 16'd4, 8'd0}, "ILA_STATUS2 trig_offset=4");

        select_ch(8'd2);                       // status again: rewind
        dr_read32(v32);
        select_ch(8'd3);                       // ILA_DATA burst
        dr_burst_check(100, 8);

        // burst completion auto re-arms: capture a second window
        repeat (8) @(posedge clk);            // rearm toggle syncs to clk
        for (i = 200; i < 204; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 204; i < 208; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL ILA not frozen after auto re-arm capture");
        end
        select_ch(8'd2);
        dr_read32(v32);
        expect32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, 16'd8},
                 "ILA_STATUS after auto re-arm");
        select_ch(8'd3);
        dr_burst_check(200, 8);

        // auto-rotate sweeps user channels only (2), never the ILA channels
        ir_load(IR_ER2);
        dr_write8(8'hFF);                       // auto on, restart at ch0
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, 32'hCAFE_0000, "auto ch0");
        dr_read32(v32);
        expect32(v32, 32'hBEEF_0001, "auto ch1");
        dr_read32(v32);
        expect32(v32, 32'hCAFE_0000, "auto wraps to ch0, skips ILA");

        // ---- software-selectable trigger source (ER2 control writes) ------
        // Control write value 0b111_a_sss (0x70..0x77): a=arm strobe,
        // sss=source.  Here: DEPTH=16, POST_LEN=4 -> full window at 12 pre.

        // (a) src=3 "full" + arm: fires when 12 samples stored since arm;
        //     no external trigger pulse at all.
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'h7B);               // 111_1_011: arm, src=3
        ir_load(IR_ER1);
        repeat (4) @(posedge clk);              // ctl_src/ctl_arm sync to clk
        for (i = 300; i < 312; i = i + 1) push(i[31:0]);   // pre region fills
        for (i = 312; i < 316; i = i + 1) push(i[31:0]);   // POST_LEN samples
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL src=full: ILA not frozen after 16 samples");
        end
        select_ch(8'd2);
        dr_read32(v32);
        expect32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, 16'd16},
                 "src=full capture_len=DEPTH");
        select_ch(8'd4);
        dr_read32(v32);
        expect32(v32, {8'hA7, 16'd12, 5'b00000, 3'd3},
                 "STATUS2 trig_offset=12 src readback=3");

        // (b) src=1 trig_alt + arm: alternate trigger input drives capture.
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'h79);               // 111_1_001: arm, src=1
        ir_load(IR_ER1);
        repeat (4) @(posedge clk);
        for (i = 400; i < 404; i = i + 1) push(i[31:0]);   // fill PRE_MIN
        @(negedge clk); trig_alt = 1'b1;
        @(negedge clk); trig_alt = 1'b0;
        for (i = 404; i < 408; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL src=trig_alt: ILA not frozen");
        end
        select_ch(8'd2);
        dr_read32(v32);
        expect32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, 16'd8},
                 "src=trig_alt capture_len=8");
        select_ch(8'd4);
        dr_read32(v32);
        expect32(v32, {8'hA7, 16'd4, 5'b00000, 3'd1},
                 "STATUS2 trig_offset=4 src readback=1");

        // (c) back to default src=0: the external trigger input works again.
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'h78);               // 111_1_000: arm, src=0
        ir_load(IR_ER1);
        repeat (4) @(posedge clk);
        for (i = 500; i < 504; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 504; i < 508; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL src=default: ILA not frozen");
        end
        select_ch(8'd4);
        dr_read32(v32);
        expect32(v32, {8'hA7, 16'd4, 5'b00000, 3'd0},
                 "STATUS2 src readback=0");

        // (d) non-control channel select must NOT change the source.
        select_ch(8'd0);
        dr_read32(v32);
        expect32(v32, 32'hCAFE_0000, "channel select after control writes");
        select_ch(8'd4);
        dr_read32(v32);
        expect32(v32[2:0], 3'd0, "src unchanged by channel select");

        // (e) src=2 "immediate": the trigger level is constant, so the ILA
        //     captures as soon as the control write arms it (PRE_MIN=4).
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'h7A);               // 111_1_010: arm, src=2
        ir_load(IR_ER1);
        repeat (4) @(posedge clk);              // ctl_src/ctl_arm sync to clk
        for (i = 600; i < 608; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL src=immediate: ILA not frozen");
        end
        select_ch(8'd2);
        dr_read32(v32);
        expect32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, 16'd8},
                 "src=immediate capture_len=8");
        select_ch(8'd4);
        dr_read32(v32);
        expect32(v32, {8'hA7, 16'd4, 5'b00000, 3'd2},
                 "STATUS2 src readback=2");

        // (e) out-of-range channel select (beyond CHANNELS+2): the ER2
        // readback holds the raw register, the ER1 read clamps to ch0.
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'd99);
        ir_load(IR_ER2);
        dr_read8(v8);
        expect8(v8, 8'd99, "ER2 readback holds raw out-of-range index");
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, 32'hCAFE_0000, "ER1 read of out-of-range clamps to ch0");

        // ---- mid-stream channel switch: stream_on must clear ------------
        // (an er1_capture on a NON-data channel while stream_on=1)
        repeat (8) @(posedge clk);            // rearm sync
        for (i = 300; i < 304; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 304; i < 308; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL midstream: ILA not frozen");
        end
        select_ch(8'd3);                       // ILA_DATA
        dr_read32(v32);                        // one word: the stream is live
        if (dut.stream_on !== 1'b1) begin
            $display("FAIL midstream: stream_on not set after the first data word");
            errors = errors + 1;
        end
        select_ch(8'd2);                       // a capture on ANOTHER channel
        dr_read32(v32);                        // -> er1_capture with stream_on=1
        if (dut.stream_on !== 1'b0) begin
            $display("FAIL midstream: stream_on not cleared by the status capture");
            errors = errors + 1;
        end else
            $display("pass midstream: stream_on cleared by a status capture");
        // ---- mid-stream channel switch: stream_on must clear ------------
        // (an er1_capture on a NON-data channel while stream_on=1)
        // NOTE: the trigger-source tests above left src=3 (full) selected and
        // the wrapper pre_fill saturated -> the ILA is in a continuous
        // capture loop; switch back to src=0 (external) + arm first.
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'h78);              // 111_1_000: arm, src=0
        ir_load(IR_ER1);
        repeat (8) @(posedge clk);             // ctl sync
        for (i = 600; i < 604; i = i + 1) push(i[31:0]);
        @(negedge clk); trigger = 1'b1;
        @(negedge clk); trigger = 1'b0;
        for (i = 604; i < 608; i = i + 1) push(i[31:0]);
        repeat (2) @(posedge clk);
        if (!ila_frozen) begin
            errors = errors + 1;
            $display("FAIL midstream: ILA not frozen");
        end
        select_ch(8'd3);                       // ILA_DATA
        dr_read32(v32);                        // one word: the stream is live
        if (dut.stream_on !== 1'b1) begin
            $display("FAIL midstream: stream_on not set after the first data word");
            errors = errors + 1;
        end
        select_ch(8'd2);                       // a capture on ANOTHER channel
        dr_read32(v32);                        // -> er1_capture with stream_on=1
        if (dut.stream_on !== 1'b0) begin
            $display("FAIL midstream: stream_on not cleared by the status capture");
            errors = errors + 1;
        end else
            $display("pass midstream: stream_on cleared by a status capture");
        // (a fresh-capture readback after the abort is covered by the
        // trigger-source tests above; the stream_on clear is the target here)

        if (errors == 0) $display("RESULT: PASS ecp5_jtagg_ila");
        else begin
            $display("RESULT: FAIL ecp5_jtagg_ila (%d)", errors);
            $fatal(1, "tb_ecp5_jtagg_ila failed");
        end
        $finish;
    end

    initial begin
        #5000000;
        $display("RESULT: FAIL ecp5_jtagg_ila (timeout)");
        $fatal(1, "tb_ecp5_jtagg_ila failed");
    end
endmodule
