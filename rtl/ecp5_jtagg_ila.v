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
//   CHANNELS+2  ILA_STATUS2  {8'hA7, trig_offset[15:0], 8'd0}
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
    input  wire        trigger,
    output wire        ila_triggered,
    output wire        ila_frozen
);

    localparam [7:0] CH_STATUS  = CHANNELS[7:0];
    localparam [7:0] CH_DATA    = CHANNELS[7:0] + 8'd1;

    wire        jtck;
    wire [7:0]  channel;
    wire        er1_capture;
    wire        er1_shift;

    wire [31:0] ila_rd_data;
    wire        ila_triggered_rd;
    wire        ila_frozen_rd;
    wire [31:0] ila_capture_len;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] ila_trig_offset;   // only [15:0] fits ILA_STATUS2
    /* verilator lint_on UNUSEDSIGNAL */

    wire [31:0] status_word  = {8'hA6, ila_frozen_rd, ila_triggered_rd,
                                6'd0, ila_capture_len[15:0]};
    wire [31:0] status2_word = {8'hA7, ila_trig_offset[15:0], 8'd0};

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
    //  - data capture: advance (prefetch window[1] into rd_data)
    //  - bit 29 of each word: advance again so rd_data holds the word
    //    after next in time to latch it at bit 2 of the following word
    // Auto re-arm: when a burst readout completes, toggle across to the
    // sample clock domain and pulse the ILA arm, so the next trigger is
    // captured without a host command or reset. (arm input also works.)
    /* verilator lint_off PROCASSINIT */
    reg        rearm_toggle = 1'b0;
    reg [2:0]  rearm_sync   = 3'd0;
    /* verilator lint_on PROCASSINIT */
    always @(posedge clk) rearm_sync <= {rearm_sync[1:0], rearm_toggle};
    wire arm_pulse = rearm_sync[2] ^ rearm_sync[1];

    wire ila_rewind  = status_capture;
    wire ila_advance = data_capture ||
                       (stream_shift && (bit_cnt == 5'd29) &&
                        (word_cnt + 32'd2 < burst_len));

    /* verilator lint_off PINCONNECTEMPTY */
    datapath_ila_bram #(
        .DATA_W(32), .DEPTH(DEPTH), .POST_LEN(POST_LEN), .PRE_MIN(PRE_MIN)
    ) u_ila (
        .clk(clk), .reset_n(reset_n), .arm(arm | arm_pulse),
        .capture_en(capture_en),
        .sample_valid(sample_valid), .data(sample_data), .trigger(trigger),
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
        .er1_stream_bit(shift_reg[0])
    );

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
                if (word_cnt + 32'd1 >= burst_len)
                    stream_on <= 1'b0;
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
