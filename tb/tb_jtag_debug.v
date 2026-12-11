// tb_jtag_debug: self-check for jtag_debug.v fabric logic, including the
// auto-rotate scan mode, using a behavioral TAP + JTAGG pin model.
// ----------------------------------------------------------------------------
// In SIM the JTAGG primitive inside jtag_debug.v is replaced by TB-driven
// pin regs (see the `ifdef SIM block there). Pin semantics modeled here:
//   jce1/jce2 : high from Capture-DR through Shift-DR when IR == ER1/ER2
//   jshift    : high during Shift-DR
//   jupdate   : high during the Update-DR cycle
//   jtdi      : raw TDI re-clocked on JTCK (one cycle behind the TB drive)
//   jrstn     : low in Test-Logic-Reset
// The TAP advances state on the rising edge; the DUT samples the pins on
// the same edge, seeing the pre-edge (old) pin values, JTAG-style.
//
// Checks:
//   1. manual select + ER1 readback of an arbitrary channel
//   2. ER2 write 0x7F enables auto mode, channel restarts at 0
//   3. auto reads return channels 0..11 in order, then wrap
//   4. TAP reset leaves manual mode, channel 0
//   5. manual select still works after auto mode
// ----------------------------------------------------------------------------
`timescale 1ns / 1ps

module tb_jtag_debug;
    localparam CHANNELS = 12;
    localparam IR_ER1 = 8'h32;
    localparam IR_ER2 = 8'h38;
    localparam HALF = 83;   // ~6 MHz TCK

    // TAP states
    localparam TL_RESET = 0, RUN_IDLE = 1, SELECT_DR = 2, CAPTURE_DR = 3,
               SHIFT_DR = 4, EXIT1_DR = 5, PAUSE_DR = 6, EXIT2_DR = 7,
               UPDATE_DR = 8, SELECT_IR = 9, CAPTURE_IR = 10, SHIFT_IR = 11,
               EXIT1_IR = 12, PAUSE_IR = 13, EXIT2_IR = 14, UPDATE_IR = 15;

    reg jtck_model = 1'b0;
    reg tms_raw = 1'b1;
    reg tdi_raw = 1'b0;
    integer state = TL_RESET;
    reg [7:0] ir_reg = 8'h00;

    // DUT
    reg [CHANNELS*32-1:0] probes;
    genvar gi;
    generate
        for (gi = 0; gi < CHANNELS; gi = gi + 1) begin : g_probe
            assign probes[gi*32 +: 32] = {8'hA0 + gi[7:0], gi[7:0], 16'h0000};
        end
    endgenerate

    jtag_debug #(.CHANNELS(CHANNELS)) dut (.probes(probes));

    // ---- JTAGG pin model (drives dut's SIM pin regs hierarchically) -------
    // Combinational from the TAP state: the DUT samples them at the rising
    // edge of jtck, i.e. the value belonging to the cycle in progress.
    always @(*) begin
        dut.jshift  = (state == SHIFT_DR);
        dut.jupdate = (state == UPDATE_DR);
        dut.jce1    = (state == CAPTURE_DR || state == SHIFT_DR)
                      && (ir_reg == IR_ER1);
        dut.jce2    = (state == CAPTURE_DR || state == SHIFT_DR)
                      && (ir_reg == IR_ER2);
        dut.jrstn   = (state != TL_RESET);
    end
    // JTDI is re-clocked by the JTAGG primitive: one JTCK behind the drive.
    always @(posedge jtck_model) dut.jtdi <= tdi_raw;

    // TAP next-state (standard JTAG FSM)
    function integer tap_next;
        input integer s;
        input tms;
        begin
            case (s)
                TL_RESET:   tap_next = tms ? TL_RESET : RUN_IDLE;
                RUN_IDLE:   tap_next = tms ? SELECT_DR : RUN_IDLE;
                SELECT_DR:  tap_next = tms ? SELECT_IR : CAPTURE_DR;
                CAPTURE_DR: tap_next = tms ? EXIT1_DR : SHIFT_DR;
                SHIFT_DR:   tap_next = tms ? EXIT1_DR : SHIFT_DR;
                EXIT1_DR:   tap_next = tms ? UPDATE_DR : PAUSE_DR;
                PAUSE_DR:   tap_next = tms ? EXIT2_DR : PAUSE_DR;
                EXIT2_DR:   tap_next = tms ? UPDATE_DR : SHIFT_DR;
                UPDATE_DR:  tap_next = tms ? SELECT_DR : RUN_IDLE;
                SELECT_IR:  tap_next = tms ? TL_RESET : CAPTURE_IR;
                CAPTURE_IR: tap_next = tms ? EXIT1_IR : SHIFT_IR;
                SHIFT_IR:   tap_next = tms ? EXIT1_IR : SHIFT_IR;
                EXIT1_IR:   tap_next = tms ? UPDATE_IR : PAUSE_IR;
                PAUSE_IR:   tap_next = tms ? EXIT2_IR : PAUSE_IR;
                EXIT2_IR:   tap_next = tms ? UPDATE_IR : SHIFT_IR;
                UPDATE_IR:  tap_next = tms ? SELECT_DR : RUN_IDLE;
                default:    tap_next = TL_RESET;
            endcase
        end
    endfunction

    task tck(input tms, input tdi);
        begin
            tms_raw = tms;
            tdi_raw = tdi;
            #(HALF) begin
                jtck_model = 1'b1;        // clocks the jtdi re-clock reg
                dut.jtck   = 1'b1;        // rising edge: DUT samples pins
            end
            #(HALF) begin
                jtck_model = 1'b0;
                dut.jtck   = 1'b0;
                state = tap_next(state, tms);
            end
        end
    endtask

    task tap_reset;
        begin
            state = TL_RESET;             // jrstn falls (combinational model)
            #(2 * HALF);
            repeat (5) tck(1'b1, 1'b0);
            tck(1'b0, 1'b0);              // -> Run-Test/Idle (jrstn rises)
        end
    endtask

    task ir_load(input [7:0] ir);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b1, 1'b0);  // Select-DR -> Select-IR
            tck(1'b0, 1'b0);  // Select-IR -> Capture-IR
            tck(1'b0, 1'b0);  // capture edge: Capture-IR -> Shift-IR
            for (k = 0; k < 7; k = k + 1)
                tck(1'b0, ir[k]);
            tck(1'b1, ir[7]); // 8th bit + Exit1-IR
            tck(1'b1, 1'b0);  // Update-IR
            ir_reg = ir;      // jce decode uses it from the next Capture-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    task dr_write8(input [7:0] v);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge: Capture-DR -> Shift-DR
            for (k = 0; k < 7; k = k + 1)
                tck(1'b0, v[k]);
            tck(1'b1, v[7]);  // last bit + Exit1-DR
            tck(1'b1, 1'b0);  // Update-DR (DUT commits)
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    task dr_read8(output [7:0] v);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge -> er2_dr = {0, channel}
            v[0] = dut.er2_dr[0];
            for (k = 1; k < 7; k = k + 1) begin
                tck(1'b0, 1'b0);
                v[k] = dut.er2_dr[0];
            end
            tck(1'b1, 1'b0);  // last bit + Exit1-DR
            v[7] = dut.er2_dr[0];
            tck(1'b1, 1'b0);  // Update-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    task dr_read32(output [31:0] v);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge -> er1_dr = selected
            for (k = 0; k < 32; k = k + 1) begin
                v[k] = dut.er1_dr[0];   // TDO valid before the shift edge
                tck(k == 31, 1'b0);      // 32nd edge with TMS=1 -> Exit1-DR
            end
            tck(1'b1, 1'b0);  // Update-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    // Continuous stream: one Shift-DR of nwords*32 bits, TMS=0 until the very
    // last bit. IR must already be ER1 (ir_load leaves the TAP in RTI).
    // TDO for each bit is sampled before its shift edge, matching the DUT.
    reg [31:0] sw [0:15];
    integer    sw_n;
    task dr_stream32(input integer nwords);
        integer k, w;
        reg [31:0] word;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge -> er1_dr = selected
            for (w = 0; w < nwords; w = w + 1) begin
                for (k = 0; k < 32; k = k + 1) begin
                    word[k] = dut.er1_dr[0];
                    tck((w == nwords - 1) && (k == 31), 1'b0);
                end
                sw[w] = word;
            end
            sw_n = nwords;
            tck(1'b1, 1'b0);  // Update-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    integer errors = 0;

    task expect32(input [31:0] got, input [31:0] exp, input [8*48-1:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got %08X expected %08X", what, got, exp);
            end else begin
                $display("pass %0s", what);
            end
        end
    endtask

    task expect8(input [7:0] got, input [7:0] exp, input [8*48-1:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL %0s: got %02X expected %02X", what, got, exp);
            end else begin
                $display("pass %0s", what);
            end
        end
    endtask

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

        // 3b. streaming scan: one continuous DR shift returns consecutive
        // channels without leaving Shift-DR (host packs 11 reads per packet).
        ir_load(IR_ER1);
        dr_stream32(11);
        for (i = 0; i < 11; i = i + 1)
            expect32(sw[i], expected_ch(i), "stream ch");
        ir_load(IR_ER1);
        dr_stream32(11);            // continues at ch11, then wraps
        for (i = 0; i < 11; i = i + 1)
            expect32(sw[i], expected_ch((11 + i) % CHANNELS),
                     "stream wrap ch");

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

        if (errors == 0) $display("tb_jtag_debug: ALL PASS");
        else             $display("tb_jtag_debug: %d FAILURES", errors);
        $finish;
    end

endmodule
