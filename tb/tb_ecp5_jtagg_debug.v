// tb_ecp5_jtagg_debug: self-check for ecp5_jtagg_debug fabric logic,
// including the auto-rotate scan mode. TAP/JTAGG pin model and access
// tasks are shared via tb/jtag_tap_model.vh.

// Checks:
//   1. manual select + ER1 readback of an arbitrary channel
//   2. ER2 write 0x7F enables auto mode, channel restarts at 0
//   3. auto reads return channels 0..11 in order, then wrap
//   4. TAP reset leaves manual mode, channel 0
//   5. manual select still works after auto mode
//   6. er2_wr_toggle shim: one toggle per ER2 write, zero on ER1 reads,
//      and a stretched Update-DR (the fast path holds JUPDATE over 2+ JTCK
//      edges) still toggles exactly once
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_ecp5_jtagg_debug;
    localparam CHANNELS = 12;

    reg [CHANNELS*32-1:0] probes;
    genvar gi;
    generate
        for (gi = 0; gi < CHANNELS; gi = gi + 1) begin : g_probe
            assign probes[gi*32 +: 32] = {8'hA0 + gi[7:0], gi[7:0], 16'h0000};
        end
    endgenerate

    ecp5_jtagg_debug #(.CHANNELS(CHANNELS)) dut (
        .probes(probes), .jtck_out(), .channel_out(), .er1_capture(),
        .er1_shift(), .er1_stream_en(1'b0), .er1_stream_bit(1'b0));

`define JTAG_DUT dut
`include "jtag_tap_model.vh"

    function [31:0] expected_ch;
        input integer ch;
        begin
            expected_ch = {8'hA0 + ch[7:0], ch[7:0], 16'h0000};
        end
    endfunction

    reg [31:0] v32;
    reg [7:0]  v8;
    integer i;

    initial begin
        // power-on: DUT held in reset until first tap_reset
        tap_reset();
        #(2 * HALF);

        // 1. reset state: manual mode, channel 0
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, expected_ch(0), "reset default ch0");

        // 2. manual select ch3 + readback + read
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'd3);
        ir_load(IR_ER2);
        dr_read8(v8);
        expect8(v8, 8'd3, "ER2 readback ch3");
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, expected_ch(3), "manual read ch3");

        // 3. auto enable: write 0x7F, readback restarts at 0
        ir_load(IR_ER2);
        dr_write8(8'hFF);       // enable bit + 0x7F
        ir_load(IR_ER2);
        dr_read8(v8);
        expect8(v8, 8'd0, "auto enable restarts at ch0");

        ir_load(IR_ER1);
        for (i = 0; i < CHANNELS; i = i + 1) begin
            dr_read32(v32);
            expect32(v32, expected_ch(i), "auto sweep ch");
        end
        for (i = 0; i < CHANNELS; i = i + 1) begin
            dr_read32(v32);
            expect32(v32, expected_ch(i), "auto wrap ch");
        end

        // 4. TAP reset leaves auto mode, channel 0
        tap_reset();
        ir_load(IR_ER2);
        dr_read8(v8);
        expect8(v8, 8'd0, "TAP reset back to ch0 (auto off)");
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, expected_ch(0), "post-reset read ch0");

        // 5. manual select still works after auto mode
        ir_load(IR_ER2);
        dr_write8(8'h80 | 8'd5);
        ir_load(IR_ER1);
        dr_read32(v32);
        expect32(v32, expected_ch(5), "manual ch5 after auto");

        // 6. er2_wr_toggle shim: EXACTLY one toggle per committed ER2 write
        //    (the JUPDATE level may stretch across 2+ JTCK edges on the real
        //    fast path; a level-fed toggle would flip multiple times and the
        //    loader would double-shift / double-commit)
        begin
            reg t_before;
            t_before = dut.ev_toggle;

            // 6a. plain ER1 read: no ER2 commit, no toggle
            ir_load(IR_ER1);
            dr_read32(v32);
            if (dut.ev_toggle !== t_before) begin
                $display("FAIL toggle: ER1 read changed er2_wr_toggle");
                errors = errors + 1;
            end else $display("pass toggle: ER1 read leaves toggle alone");

            // 6b. normal ER2 write: exactly one toggle
            // (the shim flips at the posedge AFTER the commit posedge, so
            // idle a few TCKs before checking)
            ir_load(IR_ER2);
            dr_write8(8'h80 | 8'd2);
            idle_tcks(3);
            if (dut.ev_toggle === t_before) begin
                $display("FAIL toggle: ER2 write did not toggle");
                errors = errors + 1;
            end else if (dut.ev_toggle !== ~t_before) begin
                $display("FAIL toggle: ER2 write toggled more than once");
                errors = errors + 1;
            end else $display("pass toggle: ER2 write toggles exactly once");

            // 6c. stretched Update-DR (fast path): still exactly one toggle
            t_before = dut.ev_toggle;
            ir_load(IR_ER2);
            dr_write8_stretch(8'h80 | 8'd7, 3);
            idle_tcks(3);
            if (dut.ev_toggle !== ~t_before) begin
                $display("FAIL toggle: stretched update did not toggle exactly once");
                errors = errors + 1;
            end else $display("pass toggle: stretched Update-DR toggles exactly once");

            // sanity: the stretched write still selected ch7
            ir_load(IR_ER1);
            dr_read32(v32);
            expect32(v32, expected_ch(7), "stretched update selects ch7");
        end

        // 7. er2_wdata is LATCHED at the commit and HELD until the next one:
        //    the host's fast path runs the ER2-readback access in the same
        //    USB packet, so er2_in is overwritten ~2 TCK after the commit --
        //    core-clock consumers (peq_coef_load) must never see that churn
        //    (2026-12-19 board bug: placement-dependent load corruption)
        begin
            ir_load(IR_ER2);
            dr_write8(8'h80 | 8'd9);
            idle_tcks(2);
            if (dut.er2_wdata !== 7'd9) begin
                $display("FAIL latch: er2_wdata=%h expected 09",
                         dut.er2_wdata);
                errors = errors + 1;
            end else
                $display("pass latch: er2_wdata holds the committed value");
            // churn er2_in exactly like the readback access does (shift
            // zeros through it while IR is still ER2)
            dut.er2_in = 8'h00;
            idle_tcks(4);
            if (dut.er2_wdata !== 7'd9) begin
                $display("FAIL latch: er2_wdata=%h churned, expected 09",
                         dut.er2_wdata);
                errors = errors + 1;
            end else
                $display("pass latch: er2_wdata immune to er2_in churn");
            // the next commit re-latches
            dr_write8(8'h80 | 8'd3);
            idle_tcks(2);
            if (dut.er2_wdata !== 7'd3) begin
                $display("FAIL latch: er2_wdata=%h expected 03 after next write",
                         dut.er2_wdata);
                errors = errors + 1;
            end else
                $display("pass latch: next commit re-latches er2_wdata");
        end

        if (errors == 0) $display("RESULT: PASS ecp5_jtagg_debug");
        else begin
            $display("RESULT: FAIL ecp5_jtagg_debug (%d)", errors);
            $fatal(1, "tb_ecp5_jtagg_debug failed");
        end
        $finish;
    end

endmodule
