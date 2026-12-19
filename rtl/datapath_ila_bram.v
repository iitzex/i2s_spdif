`default_nettype none
`timescale 1ns / 1ps

// Observation-only BRAM ILA / logic-analyzer primitive (prototype).
//
// BRAM successor to datapath_ila.v: same observation-only contract (no
// output feeds the observed datapath), but the sample buffer is an inferred
// dual-port RAM instead of a flop array, so DEPTH can grow to hundreds of
// samples for ~1 ECP5 DP16KD instead of exploding LUT/mux logic.
//
// Architecture (pattern follows the usual inferred-BRAM capture core):
//   Port A (clk, sample domain): circular write while ARMED, post-trigger
//     countdown in POST, no writes once FROZEN.
//   Port B (rd_clk, JTAG domain): synchronous read-only port. rd_rewind
//     resets the read pointer to the start of the frozen window; each
//     rd_advance pulse steps to the next sample. rd_data is registered, so
//     after rewind/advance it is valid one rd_clk later (in the JTAGG
//     integration the ER2 channel-select scan gives far more slack than
//     that; the ER1 capture edge itself must also generate rd_advance so
//     the captured word is the pre-advance rd_data).
//
// Inference rules that must not be broken: mem has no reset and both ports
// read synchronously. Adding an async read or a mem reset makes yosys fall
// back to distributed RAM / flops.
//
// Trigger semantics: `trigger` is accepted in ARMED once at least PRE_MIN
// samples of history exist. the frozen window is [wr_ptr - pre_len, wr_ptr +
// POST_LEN) in circular order, where pre_len = min(pre_count,
// DEPTH - POST_LEN). Samples written in POST (including one written on the
// acceptance cycle) count toward POST_LEN. POST_LEN must be < DEPTH and
// DEPTH must be a power of two.
//
// CDC: triggered/frozen are 2-flop synchronised into rd_clk. start_ptr,
// capture_len and trig_offset only change at freeze/arm in the sample
// domain and are stable while FROZEN; read them (and pulse rd_rewind) only
// after frozen_rd is seen, which is the documented host flow (read status
// channel first, then stream the data channel).
module datapath_ila_bram #(
    parameter integer DATA_W   = 32,
    parameter integer DEPTH    = 512,
    parameter integer POST_LEN = 128,
    parameter integer PRE_MIN  = 128
)(
    // Sample domain
    input  wire                  clk,
    input  wire                  reset_n,
    input  wire                  arm,          // pulse: (re)arm, clears trigger state
    input  wire                  capture_en,
    input  wire                  sample_valid,
    input  wire [DATA_W-1:0]     data,
    input  wire                  trigger,

    // Read domain (JTAG)
    input  wire                  rd_clk,
    input  wire                  rd_rewind,    // pulse: read pointer -> window start
    input  wire                  rd_advance,   // pulse: read pointer -> next sample
    // Burst readout for a single long JTAG scan: pulse rd_burst_start, then
    // rd_data holds each window sample for exactly DATA_W rd_clk cycles
    // (one bit per TCK) with rd_burst_valid high, back to back, until
    // rd_burst_done pulses. Host shifts capture_len*DATA_W bits in one scan
    // instead of one scan per sample. Start only while frozen_rd.
    input  wire                  rd_burst_start,
    output wire                  rd_burst_valid,
    output reg                   rd_burst_done,
    output reg  [DATA_W-1:0]     rd_data,
    output wire                  triggered_rd,
    output wire                  frozen_rd,

    // Status (sample domain; stable while FROZEN, see CDC note above)
    output reg                   triggered,
    output reg                   frozen,
    output reg  [31:0]           sample_count,
    output reg  [DATA_W-1:0]     last_data,
    output reg  [DATA_W-1:0]     trigger_snapshot,
    output wire [31:0]           capture_len,
    output wire [31:0]           trig_offset   // trigger position within window
);

    // max(1, ...) so an illegal DEPTH<2 still elaborates far enough for
    // the parameter guard below to report the real problem.
    localparam integer PTR_W = (DEPTH > 1) ? $clog2(DEPTH) : 1;
    // Counters only ever hold values in [0, DEPTH], so PTR_W+1 bits suffice
    // (sample_count stays 32-bit: it is a free-running liveness counter).
    localparam integer CNT_W = PTR_W + 1;

    // Parameter guards: fail loudly at elaboration/sim start instead of
    // silently misbehaving on the board. DEPTH must be a power of two
    // (circular pointers wrap by overflow), POST_LEN must leave room for
    // at least the trigger point, and PRE_MIN must be reachable.
    initial begin
        if (DATA_W < 1)
            $fatal(1, "datapath_ila_bram: DATA_W=%0d must be >= 1", DATA_W);
        if (DEPTH < 2 || (DEPTH & (DEPTH - 1)) != 0)
            $fatal(1, "datapath_ila_bram: DEPTH=%0d must be a power of two >= 2", DEPTH);
        if (POST_LEN < 0 || POST_LEN >= DEPTH)
            $fatal(1, "datapath_ila_bram: POST_LEN=%0d must be < DEPTH=%0d", POST_LEN, DEPTH);
        if (PRE_MIN < 0 || PRE_MIN > DEPTH)
            $fatal(1, "datapath_ila_bram: PRE_MIN=%0d must be <= DEPTH=%0d", PRE_MIN, DEPTH);
    end

    localparam [1:0] ST_ARMED  = 2'd0;
    localparam [1:0] ST_POST   = 2'd1;
    localparam [1:0] ST_FROZEN = 2'd2;

    // ---- sample buffer: inferred dual-port BRAM ---------------------------
    reg [DATA_W-1:0] mem [0:DEPTH-1];

    reg [1:0]        state;
    reg [PTR_W-1:0]  wr_ptr;
    reg [PTR_W-1:0]  start_ptr;
    reg [CNT_W-1:0]  pre_count;    // samples stored since arm, saturates at DEPTH
    reg [CNT_W-1:0]  post_left;    // POST samples still to store
    reg [CNT_W-1:0]  capture_len_r;
    reg [CNT_W-1:0]  trig_offset_r;

    assign capture_len = {{(32-CNT_W){1'b0}}, capture_len_r};
    assign trig_offset = {{(32-CNT_W){1'b0}}, trig_offset_r};

    // With POST_LEN==0 the frozen window is exactly the pre-trigger history
    // [wr_ptr-pre_len, wr_ptr).  A sample stored on the acceptance cycle
    // would land at mem[wr_ptr]; when the pre-trigger history saturates
    // (pre_len==DEPTH, only possible with POST_LEN==0) that slot IS
    // window[0], so the trigger-cycle sample would silently overwrite the
    // oldest window entry.  Drop the store on that one cycle: with no post
    // region by definition, the trigger-cycle sample belongs to neither
    // window half.  (For POST_LEN>=1 the same-cycle write is the documented
    // first post sample and must stay.)
    // capture_en gates trigger acceptance too: with capture disabled no
    // samples are stored, so accepting would park the FSM in POST forever.
    wire             trig_accept = (state == ST_ARMED) && trigger && capture_en &&
                                   (pre_count >= PRE_MIN[CNT_W-1:0]);
    // With POST_LEN==0 the frozen window is exactly the pre-trigger history
    // [wr_ptr-pre_len, wr_ptr).  A sample stored on the acceptance cycle
    // would land at mem[wr_ptr]; when the pre-trigger history saturates
    // (pre_len==DEPTH, only possible with POST_LEN==0) that slot IS
    // window[0], so the trigger-cycle sample would silently overwrite the
    // oldest window entry.  Drop the store on that one cycle: with no post
    // region by definition, the trigger-cycle sample belongs to neither
    // window half.  (For POST_LEN>=1 the same-cycle write is the documented
    // first post sample and must stay.)
    wire             wr_en   = sample_valid && capture_en &&
                               (state != ST_FROZEN) &&
                               !(trig_accept && (POST_LEN == 0));
    wire [CNT_W-1:0] pre_cap = DEPTH[CNT_W-1:0] - POST_LEN[CNT_W-1:0];
    wire [CNT_W-1:0] pre_len = (pre_count < pre_cap) ? pre_count : pre_cap;

    // Port A: write (read side unused; write-first not needed)
    always @(posedge clk) begin
        if (wr_en)
            mem[wr_ptr] <= data;
    end

    // ---- capture FSM -------------------------------------------------------
    always @(posedge clk) begin
        if (!reset_n || arm) begin
            state            <= ST_ARMED;
            wr_ptr           <= {PTR_W{1'b0}};
            start_ptr        <= {PTR_W{1'b0}};
            pre_count        <= {CNT_W{1'b0}};
            post_left        <= {CNT_W{1'b0}};
            capture_len_r    <= {CNT_W{1'b0}};
            trig_offset_r    <= {CNT_W{1'b0}};
            triggered        <= 1'b0;
            frozen           <= 1'b0;
            sample_count     <= 32'd0;
            last_data        <= {DATA_W{1'b0}};
            trigger_snapshot <= {DATA_W{1'b0}};
        end else begin
            if (wr_en) begin
                wr_ptr    <= wr_ptr + 1'b1;   // wraps: DEPTH is a power of two
                last_data <= data;
                if (sample_count != 32'hFFFF_FFFF)
                    sample_count <= sample_count + 1'b1;
                if ((state == ST_ARMED) && (pre_count < DEPTH[CNT_W-1:0]))
                    pre_count <= pre_count + 1'b1;
            end

            case (state)
                ST_ARMED: begin
                    if (trig_accept) begin
                        triggered        <= 1'b1;
                        trigger_snapshot <= data;
                        start_ptr        <= wr_ptr - pre_len[PTR_W-1:0];
                        trig_offset_r    <= pre_len;
                        capture_len_r    <= pre_len + POST_LEN[CNT_W-1:0];
                        if (POST_LEN == 0) begin
                            state  <= ST_FROZEN;
                            frozen <= 1'b1;
                        end else if (wr_en && (POST_LEN == 1)) begin
                            state  <= ST_FROZEN;
                            frozen <= 1'b1;
                        end else begin
                            state     <= ST_POST;
                            post_left <= POST_LEN[CNT_W-1:0] - {{(CNT_W-1){1'b0}}, wr_en};
                        end
                    end
                end
                ST_POST: begin
                    if (wr_en) begin
                        if (post_left <= 1) begin
                            state  <= ST_FROZEN;
                            frozen <= 1'b1;
                        end else begin
                            post_left <= post_left - 1'b1;
                        end
                    end
                end
                default: begin
                    // ST_FROZEN: hold everything until arm/reset.
                end
            endcase
        end
    end

    // ---- read domain -------------------------------------------------------
    reg triggered_meta, triggered_sync;
    reg frozen_meta, frozen_sync;
    always @(posedge rd_clk) begin
        triggered_meta <= triggered;
        triggered_sync <= triggered_meta;
        frozen_meta    <= frozen;
        frozen_sync    <= frozen_meta;
    end
    assign triggered_rd = triggered_sync;
    assign frozen_rd    = frozen_sync;

    reg [PTR_W-1:0] rd_ptr;
    initial begin
        rd_ptr  = {PTR_W{1'b0}};
        rd_data = {DATA_W{1'b0}};
    end

    // Burst sequencer. rd_ptr runs one sample ahead of rd_data (prefetch)
    // so the next word lands in rd_data exactly at the word boundary:
    // start -> rd_ptr=start_ptr, one prime cycle loads window[0] while
    // rd_ptr advances to start_ptr+1, then each DATA_W cycles rd_ptr
    // steps again. burst_len snapshots capture_len at start (stable while
    // frozen, which is the only legal time to start).
    localparam integer BIT_W = (DATA_W > 1) ? $clog2(DATA_W) : 1;
    localparam [BIT_W-1:0] LAST_BIT = DATA_W[BIT_W-1:0] - 1'b1;
    reg              burst_active;
    reg              burst_prime;
    reg [BIT_W-1:0]  burst_bit;
    reg [CNT_W-1:0]  burst_word;
    reg [CNT_W-1:0]  burst_len;
    initial begin
        burst_active  = 1'b0;
        burst_prime   = 1'b0;
        burst_bit     = {BIT_W{1'b0}};
        burst_word    = {CNT_W{1'b0}};
        burst_len     = {CNT_W{1'b0}};
        rd_burst_done = 1'b0;
    end
    assign rd_burst_valid = burst_active && !burst_prime;

    // Port B: synchronous read. rd_ptr updates on rewind/advance/burst;
    // rd_data follows one rd_clk later because the read is registered.
    always @(posedge rd_clk) begin
        rd_burst_done <= 1'b0;
        if (rd_burst_start) begin
            // (Re)start, even mid-burst. Empty window: done immediately.
            burst_len  <= capture_len_r;
            burst_word <= {CNT_W{1'b0}};
            burst_bit  <= {BIT_W{1'b0}};
            if (capture_len_r == {CNT_W{1'b0}}) begin
                burst_active  <= 1'b0;
                burst_prime   <= 1'b0;
                rd_burst_done <= 1'b1;
            end else begin
                burst_active <= 1'b1;
                burst_prime  <= 1'b1;
                rd_ptr       <= start_ptr;
            end
        end else if (burst_active) begin
            if (burst_prime) begin
                burst_prime <= 1'b0;
                rd_ptr      <= rd_ptr + 1'b1;   // prefetch window[1]
            end else if (burst_bit == LAST_BIT) begin
                burst_bit <= {BIT_W{1'b0}};
                if (burst_word == burst_len - 1'b1) begin
                    burst_active  <= 1'b0;
                    rd_burst_done <= 1'b1;
                end else begin
                    burst_word <= burst_word + 1'b1;
                    rd_ptr     <= rd_ptr + 1'b1;
                end
            end else begin
                burst_bit <= burst_bit + 1'b1;
            end
        end else if (rd_rewind) begin
            rd_ptr <= start_ptr;
        end else if (rd_advance) begin
            rd_ptr <= rd_ptr + 1'b1;
        end
        // rd_data reloads only at burst word boundaries (prime + last bit);
        // during a burst word it must hold steady for DATA_W cycles while
        // rd_ptr already points at the next sample.
        if (!burst_active || burst_prime ||
            (burst_bit == LAST_BIT) || rd_burst_start)
            rd_data <= mem[rd_ptr];
    end

endmodule

`default_nettype wire
