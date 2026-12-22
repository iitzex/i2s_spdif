// P3-2 (B): 24-bit I2S capture -> 24-bit FIFO -> PEQ(24-bit) -> post-PEQ 16-bit
// -> out16 + gain224.
// Verifies that i2s_rx captures the full 24-bit word, that the FIFO carries
// the untruncated 24-bit sample (P3-2B: truncation happens only AFTER the
// PEQ), that the PEQ datapath is 24-bit, and that spdif_tx stays
// AUDIO_WIDTH=16 with VOLUME_GAIN_Q8=224.
`timescale 1ns/1ps
`default_nettype none
module tb_p3_24bit_capture;
    localparam W = 24;
    reg core_clk=0, bclk=0, lrck=1, i2s_data=0, reset_n=0, clk25=0; wire spdif_out;
    always #8 core_clk=~core_clk; always #16 bclk=~bclk; always #20 clk25=~clk25;
    i2s_spdif_fifo #(.AUDIO_WIDTH(W),.I2S_DELAY(1),.FIFO_ADDR_W(10),.VOLUME_GAIN_Q8(224)) dut(
        .core_clk(core_clk), .coef_active({4{120'h008000}}), .coef_clr(1'b0), .core_reset_n(reset_n),.clk25(clk25),.bclk(bclk),.lrck(lrck),.i2s_data(i2s_data),
        .spdif_out(spdif_out),.fifo_full(),.fifo_empty(),.fifo_rd_valid(),
        .dbg_bclk(),.dbg_core(),.dbg_packed_sample(),.dbg_peq_clip(),
        .dbg_fifo_level(),.dbg_fifo_min(),.dbg_fifo_max());
    integer bit_idx,pad_idx,errs=0; reg seen=0; reg[23:0] cap=0;
    task send_slot(input ch,input[W-1:0] p);begin @(negedge bclk);lrck=ch;i2s_data=0;
        for(bit_idx=W-1;bit_idx>=0;bit_idx=bit_idx-1)begin@(negedge bclk);i2s_data=p[bit_idx];end
        for(pad_idx=W+1;pad_idx<32;pad_idx=pad_idx+1)begin@(negedge bclk);i2s_data=0;end end endtask
    // capture at each wr_en: the full 24-bit word must reach the sample path
    always @(negedge bclk) if(dut.u_rx.wr_en) begin
        cap=dut.u_rx.wr_data; seen=1;
        if(dut.sample24 !== dut.u_rx.wr_data)begin
            $display("ERR sample24 %h != wr_data %h",dut.sample24,dut.u_rx.wr_data);errs=errs+1;end
        if(dut.fifo_wr16 !== dut.u_rx.wr_data[23:8])begin
            $display("ERR monitor top16 %h != wr_data[23:8] %h",dut.fifo_wr16,dut.u_rx.wr_data[23:8]);errs=errs+1;end
    end
    initial begin
        repeat(8)@(posedge core_clk);reset_n<=1;repeat(300)@(posedge bclk);send_slot(1,0);
        send_slot(0,24'hA5B6C7); send_slot(1,24'h112233); repeat(8)@(posedge bclk);
        if(!seen)begin $display("ERR no wr_en");errs=errs+1;end
        // full 24-bit word captured (not top-16-truncated before the PEQ)
        if(cap!==24'h112233)begin $display("ERR cap got %h exp 112233",cap);errs=errs+1;end
        // FIFO word is 25-bit {ch, sample24}
        if(dut.u_fifo.WIDTH!=25)begin $display("ERR fifo width %0d exp 25",dut.u_fifo.WIDTH);errs=errs+1;end
        // PEQ input is the 24-bit FIFO read data (P3-2B)
        if($bits(dut.u_peq.sample_in)!=24)begin $display("ERR peq sample_in width %0d",$bits(dut.u_peq.sample_in));errs=errs+1;end
        // post-PEQ truncation: TX still consumes 16-bit samples with gain
        if(dut.u_tx.AUDIO_WIDTH!=16)begin $display("ERR spdif not 16-bit");errs=errs+1;end
        if(dut.u_tx.VOLUME_GAIN_Q8!=224)begin $display("ERR gain %0d",dut.u_tx.VOLUME_GAIN_Q8);errs=errs+1;end
        if($bits(dut.u_tx.sample_in)!=16)begin $display("ERR tx sample_in width %0d",$bits(dut.u_tx.sample_in));errs=errs+1;end
        if(errs==0)$display("RESULT: PASS P3-2B 24bit-through-PEQ + post-PEQ 16bit + gain224");
        else begin
            $display("RESULT: FAIL %0d",errs);
            $fatal(1, "tb_p3_24bit_capture failed");
        end
        $finish; end
endmodule
`default_nettype wire
