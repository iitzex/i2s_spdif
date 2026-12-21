`timescale 1ns/1ps
// Regression: underrun elastic repeat must alternate channels.
//
// With CHANNEL_FROM_SAMPLE=1 the subframe channel follows the sample.
// When the FIFO runs dry (sample_valid=0, tx_active=1) the transmitter
// repeats the last sample; the repeat must take the *other* channel than
// the last started subframe.  Repeating the same channel emits the same
// preamble back to back (Y,Y,Y...), frame_cnt/C-bit stall (frame_cnt only
// advances on right subframes), and receivers can lose block alignment.
//
// Also checks the ILA flag channel bit stays the channel latched at
// start_tx for the whole subframe (ila_sample_valid pulses at half_cnt==2,
// where the live cur_ch already reflects the next sample's channel).
module tb_spdif_tx_underrun;
    reg clk = 0;
    reg reset_n = 0;
    reg sample_valid = 0;
    reg sample_ch = 0;
    reg [15:0] sample_in = 16'h1234;
    wire sample_pop, spdif_out, underrun;
    wire ila_sample_valid;
    wire [31:0] ila_sample_data;

    always #4 clk = ~clk;

    spdif_tx #(
        .CHANNEL_FROM_SAMPLE(1),
        .C_FRAME_MODE(1)
    ) dut (
        .clk(clk), .reset_n(reset_n),
        .sample_valid(sample_valid), .sample_ch(sample_ch),
        .sample_in(sample_in), .sample_pop(sample_pop),
        .spdif_out(spdif_out), .underrun(underrun),
        .dbg_out_clip(), .dbg_packed_sample(),
        .ila_sample_valid(ila_sample_valid),
        .ila_sample_data(ila_sample_data), .ila_trigger()
    );

    integer errors = 0;
    integer sf_count = 0;          // subframes started
    integer underrun_sf = 0;       // underrun subframes checked
    reg prev_ch = 0;
    reg have_prev = 0;
    reg checking = 0;              // underrun phase
    reg [7:0] frame_cnt_start = 0;
    reg sf_ch_latched = 0;         // cur_ch recorded at start_tx

    // Alternate the offered sample channel on every pop, like a FIFO
    // delivering L,R,L,R...
    always @(posedge clk) if (sample_pop) sample_ch <= ~sample_ch;

    always @(posedge clk) begin
        if (dut.start_tx) begin
            sf_count = sf_count + 1;
            sf_ch_latched = dut.cur_ch;
            if (checking) begin
                underrun_sf = underrun_sf + 1;
                if (have_prev && dut.cur_ch === prev_ch) begin
                    $display("ERROR underrun subframe %0d repeats channel %b (preamble repeat)",
                             sf_count, dut.cur_ch);
                    errors = errors + 1;
                end
            end
            prev_ch = dut.cur_ch;
            have_prev = 1;
        end
        // ILA channel flag must be the latched subframe channel, not the
        // live cur_ch (which by half_cnt==2 may already be the next
        // sample's channel).
        if (ila_sample_valid && checking) begin
            if (ila_sample_data[30] !== sf_ch_latched) begin
                $display("ERROR ila channel flag %b != latched subframe channel %b",
                         ila_sample_data[30], sf_ch_latched);
                errors = errors + 1;
            end
        end
    end

    initial begin
        repeat (8) @(posedge clk);
        reset_n <= 1;
        sample_valid <= 1;
        // ~8 fresh subframes (64 clk each).
        repeat (64 * 8) @(posedge clk);
        // FIFO runs dry: elastic repeat for ~40 subframes.
        @(negedge clk) sample_valid = 0;
        frame_cnt_start = dut.frame_cnt;
        checking = 1;
        repeat (64 * 40) @(posedge clk);
        checking = 0;

        if (underrun_sf < 30) begin
            $display("ERROR only %0d underrun subframes observed", underrun_sf);
            errors = errors + 1;
        end
        // frame_cnt advances once per right subframe: ~20 over 40
        // underrun subframes if channels alternate; stalls if stuck on L,
        // and C-bit positions are never reached in order if stuck.
        if (dut.frame_cnt - frame_cnt_start < 8'd15) begin
            $display("ERROR frame_cnt advanced %0d -> %0d during underrun (C-bit stall)",
                     frame_cnt_start, dut.frame_cnt);
            errors = errors + 1;
        end else
            $display("ok    frame_cnt %0d -> %0d during underrun",
                     frame_cnt_start, dut.frame_cnt);

        if (errors == 0)
            $display("RESULT: PASS spdif_tx_underrun subframes=%0d underrun_sf=%0d",
                     sf_count, underrun_sf);
        else begin
            $display("RESULT: FAIL spdif_tx_underrun errors=%0d", errors);
            $fatal(1, "tb_spdif_tx_underrun failed");
        end
        $finish;
    end

    initial begin
        repeat (20000) @(posedge clk);
        $display("RESULT: FAIL spdif_tx_underrun timeout");
        $fatal(1, "tb_spdif_tx_underrun timeout");
    end
endmodule
