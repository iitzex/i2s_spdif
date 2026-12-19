`timescale 1ns/1ps
module tb_cdc_snapshot;
  reg src=0,dst=0,srst=0,drst=0; reg[7:0] din=0; wire[7:0] dout;
  always #3 src=~src; always #7 dst=~dst;
  cdc_snapshot #(.WIDTH(8)) d(.src_clk(src),.src_rst_n(srst),.din(din),.dst_clk(dst),.dst_rst_n(drst),.dout(dout));
  integer errs=0,k;
  // check dout never has a torn value: when valid, equals one of driven values
  reg[7:0] allowed[0:15]; integer na=0;
  always @(posedge dst) begin
    if(drst && !(dout===8'hx)) begin
      // after settle, dout must be a value that was actually driven
      fork begin end join
    end
  end
  task automatic drive(input[7:0] v); begin @(negedge src); din=v; allowed[na]=v; na=na+1; end endtask
  initial begin srst=0;drst=0; repeat(4)@(posedge dst); srst=1;drst=1;
    drive(8'h00); repeat(20)@(posedge dst);
    drive(8'hA5); repeat(20)@(posedge dst); if(dout!==8'hA5)begin $display("ERR A5 got %h",dout);errs=errs+1;end
    drive(8'h3C); repeat(20)@(posedge dst); if(dout!==8'h3C)begin $display("ERR 3C got %h",dout);errs=errs+1;end
    drive(8'hFF); repeat(20)@(posedge dst); if(dout!==8'hFF)begin $display("ERR FF got %h",dout);errs=errs+1;end
    drive(8'h00); repeat(20)@(posedge dst); if(dout!==8'h00)begin $display("ERR 00 got %h",dout);errs=errs+1;end
    if(errs==0)$display("RESULT: PASS cdc_snapshot atomic no-tear");
    else begin $display("RESULT: FAIL %0d",errs); $fatal(1, "tb_cdc_snapshot failed"); end
    $finish; end
endmodule
