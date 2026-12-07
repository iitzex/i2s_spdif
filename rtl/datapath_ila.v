`default_nettype none
`timescale 1ns / 1ps

// Observation-only ILA/logic-analyzer primitive.
//
// Stores atomic `data` snapshots in a circular buffer whenever sample_valid &&
// capture_en. `trigger` latches triggered/trigger_index/trigger_snapshot; it
// does not gate capture and does not modify the observed datapath.
//
// Synchronous `arm` clears buffer + trigger state. `reset_n` clears everything.
// `read_addr` reads the currently stored snapshot; out-of-range reads return 0.
module datapath_ila #(
    parameter integer DATA_W = 32,
    parameter integer DEPTH  = 8,
    parameter integer ADDR_W = 3
)(
    input  wire                     clk,
    input  wire                     reset_n,
    input  wire                     arm,
    input  wire                     capture_en,
    input  wire                     sample_valid,
    input  wire [DATA_W-1:0]        data,
    input  wire                     trigger,
    input  wire [ADDR_W-1:0]        read_addr,
    output reg  [DATA_W*DEPTH-1:0]  mem_flat,
    output reg  [ADDR_W-1:0]        write_ptr,
    output reg  [31:0]              sample_count,
    output reg                      triggered,
    output reg  [ADDR_W-1:0]        trigger_index,
    output reg  [DATA_W-1:0]        trigger_snapshot,
    output wire [DATA_W-1:0]        read_data,
    output reg  [DATA_W-1:0]        last_data
);

    localparam [ADDR_W-1:0] LAST_ADDR = (DEPTH - 1);

    reg [ADDR_W-1:0] read_addr_safe;
    always @(read_addr or LAST_ADDR) begin
        if (read_addr <= LAST_ADDR)
            read_addr_safe = read_addr;
        else
            read_addr_safe = {ADDR_W{1'b0}};
    end

    assign read_data = mem_flat[read_addr_safe*DATA_W +: DATA_W];

    always @(posedge clk) begin
        if (!reset_n) begin
            mem_flat        <= {DATA_W*DEPTH{1'b0}};
            write_ptr       <= {ADDR_W{1'b0}};
            sample_count    <= 32'd0;
            triggered       <= 1'b0;
            trigger_index   <= {ADDR_W{1'b0}};
            trigger_snapshot<= {DATA_W{1'b0}};
            last_data       <= {DATA_W{1'b0}};
        end else if (arm) begin
            mem_flat        <= {DATA_W*DEPTH{1'b0}};
            write_ptr       <= {ADDR_W{1'b0}};
            sample_count    <= 32'd0;
            triggered       <= 1'b0;
            trigger_index   <= {ADDR_W{1'b0}};
            trigger_snapshot<= {DATA_W{1'b0}};
            last_data       <= {DATA_W{1'b0}};
        end else begin
            if (sample_valid && capture_en) begin
                mem_flat[write_ptr*DATA_W +: DATA_W] <= data;
                last_data <= data;

                if (write_ptr == LAST_ADDR)
                    write_ptr <= {ADDR_W{1'b0}};
                else
                    write_ptr <= write_ptr + 1'b1;

                if (sample_count != 32'hFFFF_FFFF)
                    sample_count <= sample_count + 1'b1;
            end

            if (trigger && !triggered) begin
                triggered        <= 1'b1;
                trigger_index    <= write_ptr;
                trigger_snapshot <= data;
            end
        end
    end

endmodule

`default_nettype wire
