`default_nettype none
// Reusable ECP5 JTAG debug port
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

module jtag_debug #(
    parameter CHANNELS = 8
) (
    /* verilator lint_off UNUSEDSIGNAL */
    input wire [CHANNELS*32-1:0] probes  // used only outside SIM (JTAGG body)
    /* verilator lint_on UNUSEDSIGNAL */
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

    // ---- JTAGG: JTAG TAP <-> fabric bridge -------------------------------
    // Initializers give the registers a defined pre-reset state; the async
    // jrstn reset below is the real init (verilator PROCASSINIT).
    /* verilator lint_off PROCASSINIT */
    /* verilator lint_off UNUSEDSIGNAL */
    // er1_dr[0]/er2_dr[0] drive JTDO1/JTDO2 (JTAGG); unused in SIM lint.
    reg [31:0] er1_dr   = 32'd0;   // ER1 shift-out register
    reg [4:0]  er1_cnt  = 5'd0;    // shift position within the 32-bit word
    reg [7:0]  er2_dr   = 8'd0;    // ER2 readback shift-out register
    /* verilator lint_on UNUSEDSIGNAL */
    reg [7:0]  er2_in   = 8'd0;    // ER2 write capture register
    reg [3:0]  er2_bit  = 4'd0;    // shifted-bit counter (8 per ER2 access)
    reg [7:0]  channel  = 8'd0;    // currently selected channel
    reg        jce1_q   = 1'b0;
    reg        jce2_q   = 1'b0;
    reg        jshift_q = 1'b0;

`ifndef SIM
    JTAGG #(.ER1("ENABLED"), .ER2("ENABLED")) u_jtagg (
        .JTDO1  (er1_dr[0]),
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

    // ---- Probe synchronization + channel mux -----------------------------
    /* verilator lint_off PROCASSINIT */
    reg [CHANNELS*32-1:0] probe_meta = {(CHANNELS*32){1'b0}};
    reg [CHANNELS*32-1:0] probe_sync = {(CHANNELS*32){1'b0}};
    /* verilator lint_on PROCASSINIT */
    always @(posedge jtck) begin
        probe_meta <= probes;
        probe_sync <= probe_meta;
    end

    wire [CH_W-1:0] chan = (channel < CHANNELS[CH_W-1:0])
                         ? channel : {CH_W{1'b0}};
    wire [31:0] selected = probe_sync[chan*32 +: 32];
    // Next channel for the streaming sweep; wraps after CHANNELS-1.
    wire [7:0] ch_next = (channel + 8'd1 >= CHANNELS[7:0])
                       ? 8'd0 : channel + 8'd1;

    // ---- ER2 readback: same shape as ER1, 8 bits -------------------------
    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            er2_dr <= 8'd0;
            jce2_q <= 1'b0;
        end else begin
            jce2_q <= jce2;
            if (jce2 && !jce2_q)
                er2_dr <= {1'b0, channel[6:0]};
            else if (jce2 && jshift)
                er2_dr <= {1'b0, er2_dr[7:1]};
        end
    end

    // ---- ER1 read + ER2 write / channel scan -----------------------------
    // ER1 capture on JCE1 rising, shift out LSB first.
    //
    // Streaming scan: with auto mode on, a single Shift-DR of N*32 bits
    // returns N consecutive channels. At every word boundary the next
    // channel's probe word is preloaded (on the 32nd shift cycle), one cycle
    // before its first bit is shifted out. A normal 32-bit read ends on that
    // same boundary, so the next capture starts at the next channel too.
    //
    // ER2 write: align JTDI with jshift_q (JTDI is one JTCK behind JSHIFT),
    // count exactly eight bits from Capture-DR, latch at Update-DR.
    //   ER2 write 0x7F  -> enable auto mode, channel restarts at 0
    //   ER2 write other -> manual mode, channel = written index
    // er2_in[7] self-clears on commit, otherwise the stale enable bit would
    // re-commit the same write at every later Update-DR.
    // ER1 reads shift in zeros, so the enable bit stays 0 and never changes
    // the channel accidentally.
    /* verilator lint_off PROCASSINIT */
    reg auto_rot = 1'b0;   // auto-rotate scan mode
    /* verilator lint_on PROCASSINIT */
    always @(posedge jtck or negedge jrstn) begin
        if (!jrstn) begin
            er1_dr   <= 32'd0;
            er1_cnt  <= 5'd0;
            jce1_q   <= 1'b0;
            er2_in   <= 8'd0;
            er2_bit  <= 4'd0;
            channel  <= 8'd0;
            jshift_q <= 1'b0;
            auto_rot <= 1'b0;
        end else begin
            jshift_q <= jshift;
            jce1_q   <= jce1;
            if (jce2 && !jce2_q)
                er2_bit <= 4'd0;
            else if (jshift_q && (er2_bit < 4'd8)) begin
                er2_in  <= {jtdi, er2_in[7:1]};  // LSB-first serial in
                er2_bit <= er2_bit + 4'd1;
            end
            if (jce1 && !jce1_q) begin
                er1_dr  <= selected;
                er1_cnt <= 5'd0;
            end else if (jce1 && jshift) begin
                if (auto_rot && (er1_cnt == 5'd31)) begin
                    er1_dr  <= probe_sync[ch_next*32 +: 32];
                    er1_cnt <= 5'd0;
                    channel <= ch_next;
                end else begin
                    er1_dr  <= {1'b0, er1_dr[31:1]};
                    er1_cnt <= er1_cnt + 5'd1;
                end
            end
            // Update-DR last so a committed ER2 write always wins.
            if (jupdate) begin
                if (er2_in[7]) begin
                    er2_in[7] <= 1'b0;
                    if (er2_in[6:0] == 7'h7F) begin
                        auto_rot <= 1'b1;
                        channel  <= 8'd0;
                    end else begin
                        auto_rot <= 1'b0;
                        channel  <= {1'b0, er2_in[6:0]};
                    end
                end
            end
        end
    end

endmodule
