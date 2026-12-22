// Debug TB: i2s_spdif_fifo with TEST_TONE=1 -- watch the DDS -> PEQ -> peak
// chain (dbg_tone) that the MEASURE bitstream exposes on JTAG ch13.
`timescale 1ns/1ps
`default_nettype none
module tb_tone_dbg;
    reg core_clk=0, bclk=0, lrck=1, i2s_data=0, reset_n=0, clk25=0;
    wire spdif_out;
    wire [31:0] dbg_tone;
    wire [21:0] dbg_fs;
    always #5 core_clk=~core_clk;    // 10 ns  (128*Fs)
    always #10 bclk=~bclk;           // 20 ns  (64*Fs)
    always #20 clk25=~clk25;
    // LRCK: toggle every 32 bclk negedges -> LRCK period = 64 bclk (I2S frame)
    reg [5:0] lr_div = 6'd0;
    always @(negedge bclk) begin
        lr_div <= lr_div + 6'd1;
        if (lr_div[4:0] == 5'd31)
            lrck = ~lrck;
    end

    i2s_spdif_fifo #(.AUDIO_WIDTH(24),.I2S_DELAY(1),.FIFO_ADDR_W(10),
                     .VOLUME_GAIN_Q8(256),.TEST_TONE(1)) dut(
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0), .core_reset_n(reset_n),.clk25(clk25),
        .bclk(bclk),.lrck(lrck),.i2s_data(i2s_data),
        .spdif_out(spdif_out),.fifo_full(),.fifo_empty(),.fifo_rd_valid(),
        .dbg_bclk(),.dbg_core(),.dbg_packed_sample(),.dbg_peq_clip(),
        .dbg_fs(dbg_fs),.dbg_tone(dbg_tone),
        .dbg_fifo_level(),.dbg_fifo_min(),.dbg_fifo_max());

    wire [23:0] pub = dbg_tone[23:0];
    wire [5:0]  idx = dbg_tone[29:24];

    initial begin
        repeat (8) @(posedge core_clk);
        reset_n <= 1;
        // FIFO prefill (512 words x 640 ns) then watch sweep windows
        repeat (40) begin
            repeat (20000) @(posedge core_clk);
            $display("t=%0t dbg_tone=%08x idx=%0d pub=%0d | lvl=%0d ready=%b pop=%b | wrst=%b wen=%b cb=%0d | dds: swidx=%0d cnt=%0d tick=%b sout=%0d | peq_out=%0d",
                     $time, dbg_tone, idx, pub,
                     dut.u_fifo.rd_level, dut.fifo_ready, dut.sample_pop,
                     dut.wrst_n, dut.u_rx.wr_en, dut.u_rx.chan_bit,
                     dut.g_tone.u_dds.sweep_idx, dut.g_tone.u_dds.step_cnt,
                     dut.g_tone.u_dds.window_tick, dut.g_tone.u_dds.sample_out,
                     dut.sample_peq_out, dut.g_tone.peak_acc,
                     dut.g_tone.settle_cnt, dut.g_tone.dds_tick);
        end
        $finish;
    end
endmodule
`default_nettype wire
