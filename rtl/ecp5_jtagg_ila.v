`default_nettype none
`timescale 1ns / 1ps

// ecp5_jtagg_ila: single-JTAGG debug port + BRAM ILA, integrated.
// ---------------------------------------------------------------------------
// Wraps ecp5_jtagg_debug (the one JTAGG instance) and datapath_ila_bram.
// User probes occupy channels 0..CHANNELS-1; three channels are appended:
//
//   CHANNELS+0  ILA_STATUS   {8'hA6, frozen, triggered, 6'd0, capture_len[15:0]}
//   CHANNELS+1  ILA_DATA     burst readout (see below); single 32-bit read
//                            returns window[0]
//   CHANNELS+2  ILA_STATUS2  {8'hA7, trig_offset[15:0], 3'b000, ctl_src}
//
// Trigger source is software-selectable: any ER2 write with bits[6:4]==111
// (value 0x70..0x77) sets ctl_src=bits[2:0] and, with bit[3]=1, re-arms the
// ILA.  See the localparam SRC_* list below for the source map.
//
// Readout protocol (manual channel mode; auto-rotate must be off):
//   1. Select ILA_STATUS, ER1 read 32 bits. The Capture-DR edge rewinds the
//      ILA read pointer, so rd_data settles on window[0] during the scan.
//      Check magic 8'hA6, frozen=1 and capture_len.
//   2. Select ILA_DATA, ER1 scan capture_len*32 bits in ONE scan. Words
//      stream LSB-first, back to back, no dummy bits. Bits beyond
//      capture_len*32 read as 0.
//   3. trig_offset (from ILA_STATUS2) is the trigger position in the window.
// Completing a burst readout auto re-arms the ILA for the next trigger.
//
// The stream sequencer prefetches the next word through the ILA's
// rewind/advance port while the current word shifts out, so the BRAM keeps
// a single read port and still infers DP16KD.
// ---------------------------------------------------------------------------

module ecp5_jtagg_ila #(
    parameter CHANNELS = 12,
    parameter DEPTH    = 512,
    parameter POST_LEN = 128,
    parameter PRE_MIN  = 128
) (
    input  wire [CHANNELS*32-1:0] probes,
    // ILA sample interface (sample clock domain)
    input  wire        clk,
    input  wire        reset_n,
    input  wire        arm,
    input  wire        capture_en,
    input  wire        sample_valid,
    input  wire [31:0] sample_data,
    input  wire        trigger,     // trigger source 0 (default: underrun)
    input  wire        trig_alt,    // trigger source 1 (e.g. PEQ clip event)
    output wire        ila_triggered,
    output wire        ila_frozen,
    // ER2 write observation for sibling loaders (PEQ coefficients): the
    // reserved-index decoding lives in each consumer (ILA control owns
    // 0x70-0x77; the PEQ loader owns 0x6B/0x6D/0x6E/0x6F)
    // runtime PEQ coefficient loader (P5.2): instantiated HERE so it shares
    // the jtck toggle shim next to the JTAGG.  (History: when the loader
    // held ~500 jtck-clocked FFs and lived in peq_stereo, the ER2
    // channel-select writes stopped committing; the 2026-12-19 redesign
    // moved ALL loader state to core_clk, so the placement argument is
    // obsolete -- the loader stays here now only because the shim outputs
    // it needs are not exported by the upstream ILA.)
    input  wire        engine_busy,          // peq_engine mid-update
    input  wire [479:0] coef_defaults,       // compiled-in coefficients
    output wire [479:0] coef_active,         // coefficients for peq_engine
    output wire        coef_clr,             // state clear request (sticky)
    output wire [31:0] coef_dbg              // loader state (ch13 in normal builds)
);

    localparam [7:0] CH_STATUS  = CHANNELS[7:0];
    localparam [7:0] CH_DATA    = CHANNELS[7:0] + 8'd1;

    wire        jtck;
    wire [7:0]  channel;
    wire        er1_capture;
    wire        er1_shift;
    wire        er2_commit;
    wire [6:0]  er2_wdata;
    wire        er2_wr_toggle;   // one toggle per ER2 write (jtck shim)

    // ---- ER2-reserved control write (software-selectable trigger) ---------
    // ER2 write values with bits[6:4] == 3'b111 (0x70..0x77) never collide
    // with channel selects (0..CHANNELS+2) or the 0x7F auto-rotate code:
    //   bit[3]   = arm strobe (re-arm the ILA on this write)
    //   bit[2:0] = trigger source select
    // The channel register also receives the value (clamped read -> ch0),
    // and auto-rotate is left, exactly like any other channel select write.
    // Current source map (top_i2s_spdif):
    //   0 = underrun (spdif_tx elastic-repeat event)
    //   1 = PEQ clip event
    //   2 = immediate (trigger constant 1: fires at PRE_MIN, window 256)
    //   3 = full (wrapper counts samples since arm; fires at DEPTH-POST_LEN,
    //       giving the maximum window, capture_len = DEPTH)
    // The selected source is readable in ILA_STATUS2 bits[2:0].
    localparam [2:0] SRC_PEQ_CLIP  = 3'd1;  // 0 = underrun (default, no param)
    localparam [2:0] SRC_IMMEDIATE = 3'd2;
    localparam [2:0] SRC_FULL      = 3'd3;

    /* verilator lint_off PROCASSINIT */
    reg [2:0]  ctl_src_q     = 3'd0;    // selected trigger source (JTCK dom)
    reg        ctl_arm_toggle = 1'b0;  // toggles on control arm writes
    /* verilator lint_on PROCASSINIT */

    // No reset term: POR initializers above; ctl_src only changes by write.
    always @(posedge jtck) begin
        if (er2_commit && (er2_wdata[6:4] == 3'b111)) begin
            ctl_src_q <= er2_wdata[2:0];
            if (er2_wdata[3])
                ctl_arm_toggle <= ~ctl_arm_toggle;
        end
    end

    // ctl_src_q crosses into the sample clock domain: rare-changing 3 bits,
    // 2FF sync per bit is enough.
    /* verilator lint_off PROCASSINIT */
    reg [2:0] ctl_src_meta = 3'd0, ctl_src_sync = 3'd0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk) begin
        ctl_src_meta <= ctl_src_q;
        ctl_src_sync <= ctl_src_meta;
    end

    // ctl_arm_toggle (JTCK) -> sample-domain pulse, same shape as rearm.
    /* verilator lint_off PROCASSINIT */
    reg [2:0] ctl_arm_sync = 3'd0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk) ctl_arm_sync <= {ctl_arm_sync[1:0], ctl_arm_toggle};
    wire ctl_arm_pulse = ctl_arm_sync[2] ^ ctl_arm_sync[1];

    // Auto re-arm: when a burst readout completes, toggle across to the
    // sample clock domain and pulse the ILA arm, so the next trigger is
    // captured without a host command or reset. (arm input also works.)
    /* verilator lint_off PROCASSINIT */
    reg        rearm_toggle = 1'b0;
    reg [2:0]  rearm_sync   = 3'd0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk) rearm_sync <= {rearm_sync[1:0], rearm_toggle};
    wire arm_pulse = rearm_sync[2] ^ rearm_sync[1];

    // Source 3 "full": count samples since arm; fires when the pre-trigger
    // region is saturated (pre_cap = DEPTH - POST_LEN), so the frozen
    // window is the whole BRAM (capture_len = DEPTH).  Must reset on the
    // SAME arm sources as u_ila (including the post-burst auto re-arm),
    // otherwise a saturated pre_fill fires the next capture at PRE_MIN
    // (256 window instead of DEPTH).
    localparam integer PRE_FILL_T = DEPTH - POST_LEN;
    wire ila_arm = arm | arm_pulse | ctl_arm_pulse;
    /* verilator lint_off PROCASSINIT */
    reg [11:0] pre_fill = 12'd0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk) begin
        if (!reset_n || ila_arm)
            pre_fill <= 12'd0;
        else if (sample_valid && capture_en && (pre_fill < PRE_FILL_T[11:0]))
            pre_fill <= pre_fill + 12'd1;
    end


    reg trig_sel_r;
    // pre_fill as it will be after this clk edge: arm resets it, so the
    // full-source trigger must not assert on the PRE-arm value -- a stale
    // one-clk level here instantly accepted a spurious 1-word capture with
    // PRE_MIN=0 (the datapath gate pre_count >= PRE_MIN cannot block it).
    wire [11:0] pre_fill_eff = ila_arm ? 12'd0 : pre_fill;
    always @(posedge clk) begin
        case (ctl_src_sync)
            SRC_PEQ_CLIP:  trig_sel_r <= trig_alt;
            SRC_IMMEDIATE: trig_sel_r <= 1'b1;
            SRC_FULL:      trig_sel_r <= (pre_fill_eff >= PRE_FILL_T[11:0]);
            default:       trig_sel_r <= trigger;   // 0 = underrun (default)
        endcase
    end

    wire [31:0] ila_rd_data;
    wire        ila_triggered_rd;
    wire        ila_frozen_rd;
    wire [31:0] ila_capture_len;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] ila_trig_offset;   // only [15:0] fits ILA_STATUS2
    /* verilator lint_on UNUSEDSIGNAL */

    wire [31:0] status_word  = {8'hA6, ila_frozen_rd, ila_triggered_rd,
                                6'd0, ila_capture_len[15:0]};
    // low byte: {5'b00000, ctl_src_q} -- selected trigger source readback
    // (exactly 32 bits: every probe channel must stay word-aligned)
    wire [31:0] status2_word = {8'hA7, ila_trig_offset[15:0], 5'b00000, ctl_src_q};

    // Stream sequencer state (JTCK domain)
    /* verilator lint_off PROCASSINIT */
    reg [31:0] shift_reg   = 32'd0;
    reg [31:0] next_word   = 32'd0;
    reg [4:0]  bit_cnt     = 5'd0;
    reg [31:0] word_cnt    = 32'd0;
    reg [31:0] burst_len   = 32'd0;
    reg        stream_on   = 1'b0;
    /* verilator lint_on PROCASSINIT */

    wire data_capture   = er1_capture && (channel == CH_DATA);
    wire status_capture = er1_capture && (channel == CH_STATUS);
    wire stream_shift   = er1_shift && stream_on;

    // ILA read-port pulses, combinational so they land on the capture /
    // shift edge that needs them:
    //  - status capture: rewind to window[0]
    //  - data capture: advance (window[0] is in rd_data; the capture latches
    //    it and steps the pointer to window[1])
    //  - first shift edge of each FOLLOWING word (bit_cnt==0 after the
    //    bit-31 wrap, and only when the scan really continues into the next
    //    word): advance so rd_data holds word k+1 in time for the next_word
    //    latch at bit 2.  A one-word-per-access walk leaves Shift-DR after
    //    bit 31, so stream_shift is low at the would-be advance edge and the
    //    pointer advances exactly once per access, at its Capture-DR -- that
    //    keeps the host --slow readout word-aligned (an advance at bit 29
    //    fired in both modes and skipped every second word).
    //    word_cnt is 0 for the first word (the capture edge already
    //    advanced) and burst_len-1 for the last (nothing left to prefetch).

    wire ila_rewind  = status_capture;
    wire ila_advance = data_capture ||
                       (stream_shift && (bit_cnt == 5'd0) &&
                        (word_cnt != 32'd0) &&
                        (word_cnt + 32'd1 < burst_len));

    /* verilator lint_off PINCONNECTEMPTY */
    datapath_ila_bram #(
        .DATA_W(32), .DEPTH(DEPTH), .POST_LEN(POST_LEN), .PRE_MIN(PRE_MIN)
    ) u_ila (
        .clk(clk), .reset_n(reset_n),
        .arm(arm | arm_pulse | ctl_arm_pulse),
        .capture_en(capture_en),
        .sample_valid(sample_valid), .data(sample_data), .trigger(trig_sel_r),
        .rd_clk(jtck), .rd_rewind(ila_rewind), .rd_advance(ila_advance),
        .rd_burst_start(1'b0), .rd_burst_valid(), .rd_burst_done(),
        .rd_data(ila_rd_data),
        .triggered_rd(ila_triggered_rd), .frozen_rd(ila_frozen_rd),
        .triggered(ila_triggered), .frozen(ila_frozen),
        .sample_count(), .last_data(), .trigger_snapshot(),
        .capture_len(ila_capture_len), .trig_offset(ila_trig_offset)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    ecp5_jtagg_debug #(.CHANNELS(CHANNELS + 3),
                       .AUTO_CHANNELS(CHANNELS)) u_debug (
        .probes({status2_word, ila_rd_data, status_word, probes}),
        .jtck_out(jtck),
        .channel_out(channel),
        .er1_capture(er1_capture),
        .er1_shift(er1_shift),
        .er1_stream_en(stream_on),
        .er1_stream_bit(shift_reg[0]),
        .er2_commit(er2_commit),
        .er2_wdata(er2_wdata),
        .er2_wr_toggle(er2_wr_toggle)
    );
    // ---- runtime PEQ coefficient loader (P5.2) -----------------------------
    // ALL state lives in the core_clk domain; the jtck side is only the
    // toggle shim in ecp5_jtagg_debug.  See peq_coef_load.v for the ER2
    // protocol and the crossing contract.  (History: when the loader held
    // ~500 jtck-clocked FFs it had to sit next to the JTAGG or the ER2
    // channel selects stopped committing -- the 2026-12-19 redesign moved
    // the state to core_clk so placement no longer matters.)
    /* verilator lint_off PINCONNECTEMPTY */
    peq_coef_load #(
        .N_BITS(480)
    ) u_coef_load (
        .wr_toggle(er2_wr_toggle),
        .wr_data(er2_wdata),
        .clk(clk),
        .reset_n(reset_n),
        .engine_busy(engine_busy),
        .sample_valid(sample_valid),
        .defaults(coef_defaults),
        .active(coef_active),
        .clr_sticky(coef_clr),
        .dbg(coef_dbg)
    );
    /* verilator lint_on PINCONNECTEMPTY */


    always @(posedge jtck) begin
        if (data_capture) begin
            shift_reg <= ila_rd_data;       // window[0], primed by status read
            bit_cnt   <= 5'd0;
            word_cnt  <= 32'd0;
            burst_len <= ila_capture_len;
            stream_on <= (ila_capture_len != 32'd0);
        end else if (er1_capture) begin
            stream_on <= 1'b0;              // any other channel ends the stream
        end else if (stream_shift) begin
            // Last bit of the last word is presented at bit_cnt==30's edge
            // (bit 31 sampled right after it); re-arm then, since a scan of
            // exactly capture_len*32 bits has no further shift edge.
            if ((bit_cnt == 5'd30) && (word_cnt + 32'd1 >= burst_len))
                rearm_toggle <= ~rearm_toggle;
            if (bit_cnt == 5'd2)
                next_word <= ila_rd_data;   // prefetched next word is stable
            if (bit_cnt == 5'd31) begin
                bit_cnt   <= 5'd0;
                shift_reg <= next_word;
                // coverage: the stream_on clear at the bit-31 wrap is only
                // reachable via a host over-shift past the window end (the
                // burst checks exit Shift-DR at the last bit) -- waived.
                /* verilator coverage_off */
                if (word_cnt + 32'd1 >= burst_len)
                    stream_on <= 1'b0;
                /* verilator coverage_on */
                else
                    word_cnt <= word_cnt + 32'd1;
            end else begin
                bit_cnt   <= bit_cnt + 5'd1;
                shift_reg <= {1'b0, shift_reg[31:1]};
            end
        end
    end

endmodule

`default_nettype wire
