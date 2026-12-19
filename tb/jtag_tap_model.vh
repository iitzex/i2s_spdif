// jtag_tap_model.vh: shared behavioral JTAG TAP + JTAGG pin model and
// ER1/ER2 access tasks for the ecp5_jtagg testbenches. Include INSIDE the
// TB module after defining `JTAG_DUT as the hierarchical path of the
// ecp5_jtagg_debug instance (dut, or dut.u_debug inside the ILA wrapper):
//
//     `define JTAG_DUT dut.u_debug
//     `include "jtag_tap_model.vh"
//
// In SIM the JTAGG primitive is replaced by TB-driven pin regs (see the
// `ifdef SIM block in ecp5_jtagg_debug.v). Pin semantics modeled here:
//   jce1/jce2 : high from Capture-DR through Shift-DR when IR == ER1/ER2
//   jshift    : high during Shift-DR
//   jupdate   : high during the Update-DR cycle
//   jtdi      : raw TDI re-clocked on JTCK (one cycle behind the TB drive)
//   jrstn     : low in Test-Logic-Reset
// The TAP advances state on the rising edge (state regs launch at posedge,
// like the real TAP); the DUT's input bank samples the pins at the falling
// edge and its FSMs consume the banked values at the next posedge -- seeing
// the same pre-edge (old) pin pairing as before, JTAG-style.
// ER1 reads sample jtto1 (the stream-muxed TDO), so burst readout and
// plain channel reads share dr_read32.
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


    // ---- JTAGG pin model (drives dut's SIM pin regs hierarchically) -------
    // Combinational from the TAP state: the DUT samples them at the rising
    // edge of jtck, i.e. the value belonging to the cycle in progress.
    always @(*) begin
        `JTAG_DUT.jshift  = (state == SHIFT_DR);
        `JTAG_DUT.jupdate = (state == UPDATE_DR);
        `JTAG_DUT.jce1    = (state == CAPTURE_DR || state == SHIFT_DR)
                      && (ir_reg == IR_ER1);
        `JTAG_DUT.jce2    = (state == CAPTURE_DR || state == SHIFT_DR)
                      && (ir_reg == IR_ER2);
        `JTAG_DUT.jrstn   = (state != TL_RESET);
    end
    // JTDI is re-clocked by the JTAGG primitive: one JTCK behind the drive.
    always @(posedge jtck_model) `JTAG_DUT.jtdi <= tdi_raw;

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
                jtck_model = 1'b1;
                `JTAG_DUT.jtck   = 1'b1;   // posedge: DUT samples banked pins
            end
            #(HALF) begin
                state = tap_next(state, tms);   // state advances; pins follow (comb)
                jtck_model = 1'b0;
                `JTAG_DUT.jtck   = 1'b0;   // negedge: DUT banks the new pins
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

    // dr_write8 with the JUPDATE level stretched over `hold` extra of the
    // DUT's sampling edges: models the dirtyJTAG fast path, where fabric
    // jtck skew makes the (one-TAP-state) Update-DR level span 2+ fabric
    // clock edges.  A TAP cannot stay in Update-DR via TMS, so the stretch
    // is emulated by forcing the DUT's banked jupdate (the FSM input) high
    // for `hold` extra cycles after the real Update-DR.  The DUT must still
    // commit exactly once.
    task dr_write8_stretch(input [7:0] v, input integer hold);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge: Capture-DR -> Shift-DR
            for (k = 0; k < 7; k = k + 1)
                tck(1'b0, v[k]);
            tck(1'b1, v[7]);  // last bit + Exit1-DR
            tck(1'b1, 1'b0);  // -> Update-DR (real commit edge)
            // stretch: keep jupdate_n asserted for `hold` extra posedges
            // while the TAP walks on to Run-Test/Idle normally.
            force `JTAG_DUT.jupdate_n = 1'b1;
            repeat (hold) tck(1'b0, 1'b0);
            release `JTAG_DUT.jupdate_n;
            // TAP is already in Run-Test/Idle (or will be) after the tcks
        end
    endtask

    // idle TCK cycles in Run-Test/Idle: lets one-commit-per-write side
    // effects (e.g. the er2_wr_toggle shim) settle before a TB checks them
    task idle_tcks(input integer n);
        integer k;
        begin
            for (k = 0; k < n; k = k + 1) tck(1'b0, 1'b0);
        end
    endtask

    task dr_read8(output [7:0] v);
        integer k;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge -> er2_dr = {0, channel}
            v[0] = `JTAG_DUT.er2_dr[0];
            for (k = 1; k < 7; k = k + 1) begin
                tck(1'b0, 1'b0);
                v[k] = `JTAG_DUT.er2_dr[0];
            end
            tck(1'b1, 1'b0);  // last bit + Exit1-DR
            v[7] = `JTAG_DUT.er2_dr[0];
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
            v[0] = `JTAG_DUT.jtto1;
            for (k = 1; k < 31; k = k + 1) begin
                tck(1'b0, 1'b0);
                v[k] = `JTAG_DUT.jtto1;
            end
            tck(1'b1, 1'b0);  // last bit + Exit1-DR
            v[31] = `JTAG_DUT.jtto1;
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
            end else $display("pass %0s", what);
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

