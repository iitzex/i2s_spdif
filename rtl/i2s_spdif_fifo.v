// Independent-clock I2S -> async BRAM FIFO -> S/PDIF.
// Output subframe rate is core_clk/128. Source Fs and output Fs must match
// on average for FIFO level not to drift; this is not sample-rate conversion.
module i2s_spdif_fifo #(
    parameter AUDIO_WIDTH = 16,
    parameter I2S_DELAY   = 1,
    parameter FIFO_ADDR_W = 15,
    parameter VOLUME_GAIN_Q8 = 230
)(
    input  wire core_clk,
    input  wire core_reset_n,
    input  wire bclk,
    input  wire lrck,
    input  wire i2s_data,
    output wire spdif_out,
    output wire fifo_full,
    output wire fifo_empty,
    output wire fifo_rd_valid,
    // temporary JTAG diagnostics, grouped by their source clock domain
    output wire [31:0] dbg_bclk,          // bclk: {tag, peak, clip, drop, jump}
    output wire [7:0]  dbg_core,          // core_clk: {out_clip, rd_und}
    output wire [15:0] dbg_packed_sample  // core_clk: packed payload observation
);

    // BCLK-domain reset for independent input clock.
    reg [7:0] wpor = 8'd0;
    always @(posedge bclk) begin
        if (!(&wpor))
            wpor <= wpor + 8'd1;
    end
    wire wrst_n = &wpor;

    wire wr_en;
    wire [AUDIO_WIDTH-1:0] wr_data;
    wire wr_channel;

    i2s_rx #(
        .AUDIO_WIDTH(AUDIO_WIDTH),
        .I2S_DELAY(I2S_DELAY)
    ) u_rx (
        .bclk(bclk),
        .wrst_n(wrst_n),
        .lrck(lrck),
        .i2s_data(i2s_data),
        .wr_en(wr_en),
        .wr_data(wr_data),
        .wr_channel(wr_channel)
    );

    wire [AUDIO_WIDTH-1:0] fifo_rd_data;
    wire sample_pop;

    wire [15:0] fifo_wr16 = (AUDIO_WIDTH == 16) ? wr_data[15:0] : wr_data[AUDIO_WIDTH-1:AUDIO_WIDTH-16];

    // Write attempt while FIFO full -> sample dropped.
    reg [3:0] wr_drop_sat = 4'd0;
    always @(posedge bclk) begin
        if (!wrst_n)
            wr_drop_sat <= 4'd0;
        else if (wr_en && fifo_full && (wr_drop_sat != 4'd15))
            wr_drop_sat <= wr_drop_sat + 4'd1;
    end

    fifo_async #(
        .WIDTH(16),
        .ADDR_W(FIFO_ADDR_W)
    ) u_fifo (
        .wclk(bclk),
        .wrst_n(wrst_n),
        .wr_en(wr_en && !fifo_full),
        .wr_data(fifo_wr16),
        .full(fifo_full),
        .rclk(core_clk),
        .rrst_n(core_reset_n),
        .rd_en(sample_pop),
        .rd_data(fifo_rd_data),
        .rd_valid(fifo_rd_valid),
        .empty(fifo_empty)
    );

    // Read attempt while FIFO empty -> underrun.
    reg [3:0] rd_und_sat = 4'd0;
    always @(posedge core_clk) begin
        if (!core_reset_n)
            rd_und_sat <= 4'd0;
        else if (sample_pop && fifo_empty && (rd_und_sat != 4'd15))
            rd_und_sat <= rd_und_sat + 4'd1;
    end

    wire [15:0] fifo_rd16 = fifo_rd_data[15:0];

    // Read/write rates are nearly equal, so at POR the FIFO is empty and
    // spdif_tx holds its line at the first subframe boundary. Delay the first
    // pop by 1024 core_clk (~16 samples) so a buffer exists before transmit.
    reg [15:0] prefill_cnt = 16'd0;
    always @(posedge core_clk) begin
        if (!core_reset_n) prefill_cnt <= 16'd0;
        else if (prefill_cnt != 15'd32767)
            prefill_cnt <= prefill_cnt + 16'd1;
    end
    wire fifo_ready = fifo_rd_valid && (prefill_cnt >= 15'd22050);

    // ---- input diagnostics in BCLK domain ----------------------------------
    wire signed [15:0] in_s16 = wr_data[15:0];
    reg signed [15:0] in_prev = 16'sd0;
    reg [15:0] in_peak_pos = 16'h8000;
    reg [3:0] in_clip_sat = 4'd0;
    reg [3:0] in_jump_sat = 4'd0;
    reg signed [16:0] in_diff;

    always @(posedge bclk) begin
        if (!wrst_n) begin
            in_prev     <= 16'sd0;
            in_peak_pos <= 16'h8000;
            in_clip_sat <= 4'd0;
            in_jump_sat <= 4'd0;
        end else if (wr_en) begin
            if (!in_s16[15] && (in_s16 > $signed(in_peak_pos)))
                in_peak_pos <= in_s16;
            if (((in_s16 == 16'sd32767) || (in_s16 == -16'sd32768)) &&
                (in_clip_sat != 4'd15))
                in_clip_sat <= in_clip_sat + 4'd1;
            in_diff = in_s16 - in_prev;
            if (((in_diff > 17'sd60000) || (in_diff < -17'sd60000)) &&
                (in_jump_sat != 4'd15))
                in_jump_sat <= in_jump_sat + 4'd1;
            in_prev <= in_s16;
        end
    end

    wire [31:0] dbg_out_clip;

    spdif_tx #(
        .VOLUME_GAIN_Q8(VOLUME_GAIN_Q8)
    ) u_tx (
        .clk(core_clk),
        .reset_n(core_reset_n),
        .sample_valid(fifo_ready),
        .sample_in(fifo_rd16),
        .sample_pop(sample_pop),
        .spdif_out(spdif_out),
        .dbg_out_clip(dbg_out_clip),
        .dbg_packed_sample(dbg_packed_sample)
    );

    // Keep each diagnostic bus in a single clock domain; spdif_debug syncs
    // them into mclk before packing a JTAG channel.
    assign dbg_bclk = {8'hB1, in_peak_pos[15:0],
                       in_clip_sat[3:0],
                       wr_drop_sat[3:0],
                       in_jump_sat[3:0]};
    assign dbg_core = {dbg_out_clip[3:0], rd_und_sat[3:0]};

endmodule
