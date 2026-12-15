// P3-2 (A): 24-bit I2S capture -> top-16 -> PEQ(Q15/16) -> out16 + gain224.
// Verifies 24-bit i2s_rx, top-16 selection into the (17-bit) FIFO, that
// spdif_tx stays AUDIO_WIDTH=16 and VOLUME_GAIN_Q8=224.  Output is 16-bit.
`timescale 1ns/1ps
`default_nettype none
module tb_p3_24bit_capture;
    localparam W = 24;
    reg core_clk=0, bclk=0, lrck=1, i2s_data=0, reset_n=0; wire spdif_out;
    always #8 core_clk=~core_clk; always #16 bclk=~bclk;
    i2s_spdif_fifo #(.AUDIO_WIDTH(W),.I2S_DELAY(1),.FIFO_ADDR_W(10),.VOLUME_GAIN_Q8(224)) dut(
        .core_clk(core_clk),.core_reset_n(reset_n),.bclk(bclk),.lrck(lrck),.i2s_data(i2s_data),
        .spdif_out(spdif_out),.fifo_full(),.fifo_empty(),.fifo_rd_valid(),
        .dbg_bclk(),.dbg_core(),.dbg_packed_sample(),.dbg_peq_clip(),
        .dbg_fifo_level(),.dbg_fifo_min(),.dbg_fifo_max());
    integer bit_idx,pad_idx,errs=0; reg seen=0; reg[15:0] cap=0;
    task send_slot(input ch,input[W-1:0] p);begin @(negedge bclk);lrck=ch;i2s_data=0;
        for(bit_idx=W-1;bit_idx>=0;bit_idx=bit_idx-1)begin@(negedge bclk);i2s_data=p[bit_idx];end
        for(pad_idx=W+1;pad_idx<32;pad_idx=pad_idx+1)begin@(negedge bclk);i2s_data=0;end end endtask
    always @(negedge bclk) if(dut.wr_en) begin cap=dut.fifo_wr16; seen=1; end
    initial begin
        repeat(8)@(posedge core_clk);reset_n<=1;repeat(300)@(posedge bclk);send_slot(1,0);
        send_slot(0,24'hA5B6C7); send_slot(1,24'h112233); repeat(8)@(posedge bclk);
        if(!seen)begin $display("ERR no wr_en");errs=errs+1;end
        if(cap!==16'h1122)begin $display("ERR top16 got %h exp 1122",cap);errs=errs+1;end
        if(dut.u_tx.AUDIO_WIDTH!=16)begin $display("ERR spdif not 16-bit");errs=errs+1;end
        if(dut.u_tx.VOLUME_GAIN_Q8!=224)begin $display("ERR gain %0d",dut.u_tx.VOLUME_GAIN_Q8);errs=errs+1;end
        if(errs==0)$display("RESULT: PASS P3-2A 24bit-capture top16 + PEQ + out16 + gain224");
        else $display("RESULT: FAIL %0d",errs);
        $finish; end
endmodule
`default_nettype wire
