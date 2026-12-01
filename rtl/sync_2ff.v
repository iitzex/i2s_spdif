// Generic two-flop synchronizer for crossing into a destination clock domain.
// Use for slowly changing counters / status bits. A one-shot event must be
// latched in its source domain before it is synchronized.
module sync_2ff #(
    parameter WIDTH = 1
)(
    input  wire             clk,
    input  wire             rst_n,   // destination-domain reset (async assert)
    input  wire [WIDTH-1:0] din,
    output reg  [WIDTH-1:0] dout
);
    reg [WIDTH-1:0] meta = {WIDTH{1'b0}};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            meta <= {WIDTH{1'b0}};
            dout <= {WIDTH{1'b0}};
        end else begin
            meta <= din;
            dout <= meta;
        end
    end

endmodule
