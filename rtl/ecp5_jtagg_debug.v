`default_nettype none
// ecp5_jtagg_debug: reusable ECP5 JTAG debug port (single JTAGG instance)
// ---------------------------------------------------------------------------
// Uses the FPGA's hard JTAGG primitive (dedicated JTAG pins, no LPF needed):
//
//   ER1 (IR = 0x32) : read 32 bits, LSB first, from the selected channel
//   ER2 (IR = 0x38) : write the channel index, LSB first
//                       bit7 = 1 -> update channel
//                       bits[6:0] -> channel index
//                     reading ER2 returns {1'b0, channel[6:0]}
//
// Probes are a packed vector: channel i is probes[i*32 +: 32].
// Every channel must be exactly 32 bits wide; declare each as wire [31:0]
// before concatenating, otherwise the channel mapping shifts.
//
// The probe bus is synchronized into the JTCK domain with two flops, so slow
// changing signals (state, flags, counters) can be sampled safely. Fast
// one-shot events still need a trigger + latch scheme.
//
// Only the JTAGG primitive is wrapped in `ifndef SIM (it is a synthesis
// blackbox); with iverilog -DSIM the TB drives the primitive's pin semantics
// directly (see tb_jtag_debug.v), so the whole fabric logic stays under test.
//
// Timing note: JTAGG re-clocks JTDI on JTCK posedge, so JTDI is one cycle
// behind JSHIFT. ER2 write samples JTDI while the delayed JSHIFT is high;
// otherwise the enable bit is missed and the channel never updates.
// ---------------------------------------------------------------------------

`timescale 1ns / 1ps

module ecp5_jtagg_debug #(
    parameter CHANNELS = 8,
    // Auto-rotate sweeps only the first AUTO_CHANNELS channels (0 = all).
    // ecp5_jtagg_ila sets this to the user probe count so auto scans never
    // touch the ILA channels (status read rewinds, data read is a burst).
    parameter AUTO_CHANNELS = 0
) (
    /* verilator lint_off UNUSEDSIGNAL */
    input wire [CHANNELS*32-1:0] probes,  // used only outside SIM (JTAGG body)
    /* verilator lint_on UNUSEDSIGNAL */
    // Integration hooks (used by ecp5_jtagg_ila for burst readout):
    output wire        jtck_out,        // JTCK from the JTAGG primitive
    output wire [7:0]  channel_out,     // currently selected channel
    output wire        er1_capture,     // pulse: ER1 Capture-DR edge
    output wire        er1_shift,       // level: ER1 Shift-DR in progress
    input  wire        er1_stream_en,   // override JTDO1 with stream bit
    input  wire        er1_stream_bit,
    // ER2 write observation (used by ecp5_jtagg_ila for reserved-index
    // control writes; the channel state machine itself is unchanged):
    output wire        er2_commit,      // pulse: an ER2 write committed
    output wire [6:0]  er2_wdata,       // committed 7-bit payload
    // toggle handoff to core-clock consumers (peq_coef_load): flips EXACTLY
    // once per committed ER2 write.  Keep the jtck-clocked fabric load small
    // and next to the JTAGG: JTDI/JUPDATE/JCE2 are registered JTAGG outputs,
    // and same-posedge sampling of them is a hold-critical path nextpnr does
    // not analyze (a ~500-FF loader distributed across the fabric once
    // stopped ER2 channel selects from committing entirely).
    output wire        er2_wr_toggle    // one toggle per ER2 write
);

`ifdef SIM
    // SIM: the JTAGG primitive is a synthesis blackbox, so the TB drives
    // its pin semantics directly (tb_jtag_debug.v models the TAP + JTAGG
    // pins: JCE1/JCE2 at Capture-DR, JTDI re-clocked on JTCK, JUPDATE at
    // Update-DR, JRSTN low in Test-Logic-Reset).
    reg jtck = 1'b0;
    reg jtdi = 1'b0;
    reg jshift = 1'b0;
    reg jupdate = 1'b0;
    reg jce1 = 1'b0;
    reg jce2 = 1'b0;
    reg jrstn = 1'b0;
`else
    wire jtck, jtdi, jshift, jupdate, jrstn;
    wire jce1, jce2;
`endif

    localparam CH_W = 8;   // ER2 carries a 7-bit channel + 1-bit enable
    localparam AUTO_N = (AUTO_CHANNELS == 0) ? CHANNELS : AUTO_CHANNELS;

    // ---- JTAGG: JTAG TAP <-> fabric bridge -------------------------------
    // Initializers give the registers a defined pre-reset state; the async
    // jrstn reset below is the real init (verilator PROCASSINIT).
    /* verilator lint_off */  // PROCASSINIT (blanket form: CI verilator 5.020 rejects the named code)
    /* verilator lint_off UNUSEDSIGNAL */
    // er1_dr[0]/er2_dr[0] drive JTDO1/JTDO2 (JTAGG); unused in SIM lint.
    reg [31:0] er1_dr   = 32'd0;   // ER1 shift-out register
    reg [7:0]  er2_dr   = 8'd0;    // ER2 readback shift-out register
    /* verilator lint_on UNUSEDSIGNAL */
    reg [7:0]  er2_in   = 8'd0;    // ER2 write capture register
    reg [3:0]  er2_bit  = 4'd0;    // shifted-bit counter (8 per ER2 access)
    reg [7:0]  channel  = 8'd0;    // currently selected channel
    reg        jce1_q   = 1'b0;
    reg        jce2_q   = 1'b0;
    reg        jshift_q = 1'b0;
    /* verilator lint_on */

`ifndef SIM
    JTAGG #(.ER1("ENABLED"), .ER2("ENABLED")) u_jtagg (
        .JTDO1  (jtto1),
        .JTDO2  (er2_dr[0]),
        .JTCK   (jtck),
        .JTDI   (jtdi),
        .JSHIFT (jshift),
        .JUPDATE(jupdate),
        .JRSTN  (jrstn),
        .JCE1   (jce1),
        .JCE2   (jce2),
        .JRTI1  (),
        .JRTI2  ()
    );
`endif

    // ---- JTAGG output input bank (jtck NEGEDGE) ---------------------------
    // JTDI/JSHIFT/JUPDATE/JCE1/JCE2 are registered/combinational outputs of
    // the JTAGG primitive launched at the JTCK POSEDGE.  Fabric FFs sampling
    // them at the same posedge are hold-critical paths whose slack is pure
    // clock skew -- nextpnr does not analyze JTAGG-output clocks, so the
    // result depends on placement (the MEASURE=1 build broke every ER2
    // commit this way while the normal build of the same RTL worked).
    // Capturing at the NEGEDGE gives half a TCK period of margin, which no
    // placement can violate.  The bank delays visibility by half a cycle
    // but preserves the (JTDI, JSHIFT, ...) pairing exactly, so the FSMs
    // below are bit-for-bit unchanged.  Output side (JTDO1/JTDO2) is NOT
    // banked: the JTAGG registers those on its negedge, so they must keep
    // launching at the fabric posedge.
    /* verilator lint_off */  // PROCASSINIT (blanket form: CI verilator 5.020 rejects the named code)
    reg jtdi_n   = 1'b0;
    reg jshift_n = 1'b0;
    reg jce1_n   = 1'b0;
    reg jce2_n   = 1'b0;
    reg jupdate_n = 1'b0;
    /* verilator lint_on */

    always @(negedge jtck) begin
        jtdi_n    <= jtdi;
        jshift_n  <= jshift;
        jce1_n    <= jce1;
        jce2_n    <= jce2;
        jupdate_n <= jupdate;
    end

    // ---- Probe synchronization + channel mux -----------------------------
    /* verilator lint_off */  // PROCASSINIT (blanket form: CI verilator 5.020 rejects the named code)
    reg [CHANNELS*32-1:0] probe_meta = {(CHANNELS*32){1'b0}};
    reg [CHANNELS*32-1:0] probe_sync = {(CHANNELS*32){1'b0}};
    /* verilator lint_on */

    always @(posedge jtck) begin
        probe_meta <= probes;
        probe_sync <= probe_meta;
    end

    wire [CH_W-1:0] chan = (channel < CHANNELS[CH_W-1:0])
                         ? channel : {CH_W{1'b0}};
    wire [31:0] selected = probe_sync[chan*32 +: 32];

    // Stream override lets a wrapper feed a long ER1 scan (ILA burst)
    // bit by bit instead of the 32-bit channel register.
    // In SIM there is no JTAGG primitive; TBs sample jtto1 hierarchically.
    /* verilator lint_off UNUSEDSIGNAL */
    wire jtto1 = er1_stream_en ? er1_stream_bit : er1_dr[0];
    /* verilator lint_on UNUSEDSIGNAL */
    assign jtck_out    = jtck;
    assign channel_out = channel;
    assign er1_capture = jce1_n && !jce1_q;
    assign er1_shift   = jce1_n && jshift_n;

    // ---- ER1: capture on JCE1 rising, shift out LSB first ----------------
    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            er1_dr <= 32'd0;
            jce1_q <= 1'b0;
        end else begin
            jce1_q <= jce1_n;
            if (jce1_n && !jce1_q)
                er1_dr <= selected;
            else if (jce1_n && jshift_n)
                er1_dr <= {1'b0, er1_dr[31:1]};
        end
    end

    // ---- ER2 readback: same shape as ER1, 8 bits -------------------------
    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            er2_dr <= 8'd0;
            jce2_q <= 1'b0;
        end else begin
            jce2_q <= jce2_n;
            if (jce2_n && !jce2_q)
                er2_dr <= {1'b0, channel[6:0]};
            else if (jce2_n && jshift_n)
                er2_dr <= {1'b0, er2_dr[7:1]};
        end
    end

    // ---- ER2 write: align JTDI with jshift_q, latch at Update-DR ---------
    // jshift_q is one JTCK behind JSHIFT because JTDI is delayed. That also
    // leaves jshift_q high for one cycle after the 8th bit, which would shift
    // in a stray bit and move the enable bit out of er2_in[7]. Count exactly
    // eight bits from Capture-DR and ignore the trailing cycle.
    // ER1 reads shift in zeros, so the enable bit stays 0 and never changes
    // the channel accidentally.
    //
    // Auto-rotate scan (host no longer selects channels; tags self-identify):
    //   ER2 write 0x7F  -> enable auto mode, channel restarts at 0
    //   ER2 write other -> manual mode, channel = written index
    //   in auto mode, every ER1 read (jce1 seen) advances the channel at
    //   that access's Update-DR, wrapping back to 0 after AUTO_N-1
    // er2_in[7] self-clears on commit, otherwise the stale enable bit would
    // re-commit the same write at every later Update-DR.
    /* verilator lint_off */  // PROCASSINIT (blanket form: CI verilator 5.020 rejects the named code)
    reg auto_rot = 1'b0;   // auto-rotate scan mode
    reg er1_seen = 1'b0;   // an ER1 capture happened since the last advance
    reg er2_commit_r = 1'b0; // one-JTCK pulse: an ER2 write committed
    reg [6:0] er2_wdata_q = 7'd0; // payload latched at the commit edge
    /* verilator lint_on */

    assign er2_commit = er2_commit_r;
    // er2_wdata is LATCHED at the commit edge (in the FSM below) and HELD
    // until the next commit.  The host's fast path runs the ER2-readback
    // access in the SAME USB packet, so er2_in is overwritten ~2 TCK after
    // the commit; core-clock consumers sample wr_data 2-3 core_clk later,
    // so at high TCK rates they would race the churn.  The latch makes the
    // wr_data CDC rate-independent (at 2 MHz TCK it was safe by timing,
    // which is why loads worked before the latch too).
    assign er2_wdata = er2_wdata_q;

    // ---- toggle handoff shim (jtck domain, 2 FFs, next to the JTAGG) ------
    // er2_commit is a LEVEL stretched across the whole Update-DR state (the
    // fast path can hold it over 2+ JTCK edges); edge-detect it so each ER2
    // write toggles EXACTLY ONCE.  The core-clock consumer (peq_coef_load)
    // double-synchronizes er2_wr_toggle and samples er2_wdata on the edge;
    // er2_wdata is stable throughout (see the crossing contract in
    // peq_coef_load.v).
    /* verilator lint_off */  // PROCASSINIT (blanket form: CI verilator 5.020 rejects the named code)
    reg ev_toggle   = 1'b0;
    reg ev_commit_d = 1'b0;
    /* verilator lint_on */

    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            ev_toggle   <= 1'b0;
            ev_commit_d <= 1'b0;
        end else begin
            ev_commit_d <= er2_commit;
            if (er2_commit && !ev_commit_d)
                ev_toggle <= ~ev_toggle;
        end
    end
    assign er2_wr_toggle = ev_toggle;

    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            er2_in   <= 8'd0;
            er2_bit  <= 4'd0;
            channel  <= 8'd0;
            jshift_q <= 1'b0;
            auto_rot <= 1'b0;
            er1_seen <= 1'b0;
            er2_commit_r <= 1'b0;
            er2_wdata_q <= 7'd0;
        end else begin
            jshift_q <= jshift_n;
            if (jce2_n && !jce2_q)
                er2_bit <= 4'd0;
            else if (jshift_q && (er2_bit < 4'd8)) begin
                er2_in  <= {jtdi_n, er2_in[7:1]};  // LSB-first serial in
                er2_bit <= er2_bit + 4'd1;
            end
            if (jce1_n && !jce1_q)
                er1_seen <= 1'b1;
            if (jupdate_n) begin
                if (er2_in[7]) begin
                    // commit the pending ER2 write, then self-clear the
                    // enable bit so later Update-DRs cannot re-commit it.
                    // er1_seen also clears: only an ER1 capture AFTER this
                    // channel selection may advance an auto scan.
                    er2_in[7] <= 1'b0;
                    er1_seen  <= 1'b0;
                    er2_commit_r <= 1'b1;
                    er2_wdata_q  <= er2_in[6:0];   // latch at the commit edge
                    if (er2_in[6:0] == 7'h7F) begin
                        auto_rot <= 1'b1;
                        channel  <= 8'd0;
                    end else begin
                        auto_rot <= 1'b0;
                        channel  <= {1'b0, er2_in[6:0]};
                    end
                end else begin
                    er2_commit_r <= 1'b0;
                    if (auto_rot && er1_seen) begin
                        channel <= (channel >= AUTO_N[7:0] - 8'd1) ? 8'd0
                                                             : channel + 8'd1;
                        er1_seen <= 1'b0;
                    end
                end
            end else begin
                er2_commit_r <= 1'b0;
            end
        end
    end

endmodule
