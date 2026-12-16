// tb_ecp5_jtagg_debug: self-check for ecp5_jtagg_debug fabric logic,
// including the auto-rotate scan mode. TAP/JTAGG pin model and access
// tasks are shared via tb/jtag_tap_model.vh.

// Checks:
//   1. manual select + ER1 readback of an arbitrary channel
//   2. ER2 write 0x7F enables auto mode, channel restarts at 0
//   3. auto reads return channels 0..11 in order, then wrap
//   4. TAP reset leaves manual mode, channel 0
//   5. manual select still works after auto mode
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

        if (errors == 0) $display("RESULT: PASS ecp5_jtagg_debug");
        else             $display("RESULT: FAIL ecp5_jtagg_debug (%d)", errors);
        $finish;
    end

endmodule
