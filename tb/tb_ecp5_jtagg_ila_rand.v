// tb_ecp5_jtagg_ila_rand: randomized end-to-end integration test for
// ecp5_jtagg_ila over the behavioral TAP model (jtag_tap_model.vh).
//
// Per round, with a randomly selected trigger source (0 external, 1
// trig_alt, 2 immediate, 3 full):
//   1. ER2 control write arms the ILA (sometimes preceded by a decoy
//      source-only control write; the source must apply without arming and
//      ILA_STATUS2 must read back the final source).
//   2. Random samples are driven while a monitor records every stored
//      sample and the acceptance point (same reference model as
//      tb_datapath_ila_bram_rand).  Source 0/1 rounds sometimes push more
//      than DEPTH-POST_LEN pre-trigger samples to exercise the circular
//      window clamp.
//   3. Once frozen: a random user-probe readback, ILA_STATUS / ILA_STATUS2
//      field checks, then the full window read back over ONE long ER1 scan
//      (the host burst path) and compared word by word.
//   4. The burst completion auto re-arms: a second capture is taken with no
//      host command, checked via ILA_STATUS and read back with one 32-bit
//      ER1 access per word (the host --slow path, word-aligned after the
//      read-pointer fix).
//
// Configs come from defines so the Makefile can compile variants:
//   CFG_DEPTH / CFG_POST / CFG_PRE / CFG_CHANNELS (defaults 16/4/4/2).
`timescale 1ns / 1ps

module tb_ecp5_jtagg_ila_rand;
`ifdef CFG_DEPTH
    localparam DEPTH = `CFG_DEPTH;
`else
    localparam DEPTH = 16;
`endif
`ifdef CFG_POST
    localparam POST_LEN = `CFG_POST;
`else
    localparam POST_LEN = 4;
`endif
`ifdef CFG_PRE
    localparam PRE_MIN = `CFG_PRE;
`else
    localparam PRE_MIN = 4;
`endif
`ifdef CFG_CHANNELS
    localparam CHANNELS = `CFG_CHANNELS;
`else
    localparam CHANNELS = 2;
`endif

    localparam [7:0] CH_STATUS  = CHANNELS[7:0];
    localparam [7:0] CH_DATA    = CHANNELS[7:0] + 8'd1;
    localparam [7:0] CH_STATUS2 = CHANNELS[7:0] + 8'd2;

    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg        reset_n = 1'b0;
    reg        capture_en = 1'b1;
    reg        sample_valid = 1'b0;
    reg [31:0] sample_data = 32'd0;
    reg        trigger = 1'b0;
    reg        trig_alt = 1'b0;
    wire       ila_triggered, ila_frozen;

    reg [CHANNELS*32-1:0] probes = {(CHANNELS*32){1'b0}};
    reg [31:0] exp_probe [0:CHANNELS-1];

    ecp5_jtagg_ila #(
        .CHANNELS(CHANNELS), .DEPTH(DEPTH),
        .POST_LEN(POST_LEN), .PRE_MIN(PRE_MIN)
    ) dut (
        .probes(probes), .clk(clk), .reset_n(reset_n), .arm(1'b0),
        .capture_en(capture_en), .sample_valid(sample_valid),
        .sample_data(sample_data), .trigger(trigger), .trig_alt(trig_alt),
        .ila_triggered(ila_triggered), .ila_frozen(ila_frozen)
    );

`define JTAG_DUT dut.u_debug
`include "jtag_tap_model.vh"

    // ---- reference model (sample domain) -----------------------------------
    // Record every stored sample and the acceptance point; inputs are driven
    // on negedge, so sampling them on posedge is race-free.
    reg [31:0] stream [0:2*DEPTH+8];
    integer n_stored, accept_n;

    // ---- round state (declared before the tasks: iverilog binds by order) ---
    // (errors comes from jtag_tap_model.vh)
    integer seed = 32'hC0FFEE;
    integer rounds = 12;
    integer seed0;
    integer round, i;
    reg [31:0] rnd;        // $random scratch (unsigned: keep % non-negative)
    reg [31:0] pre_len, cap_len, base;
    reg [31:0] pre_len2, cap_len2, base2;
    reg [31:0] next_val = 32'd100;
    reg [31:0] v32;
    reg [2:0]  src, cur_src, decoy_src;
    reg        do_decoy;
    integer    ch;

    // Per-capture snapshots: the auto re-arm (mid-readout) fires an arm that
    // resets the recording for the NEXT capture, so the checks must use the
    // values snapshotted when the capture under test FROZE, not the live
    // accept_n/n_stored (which the re-arm's reset has already clobbered by
    // the time the checks run -- found at PRE_MIN=0/POST=1/DEPTH=64).
    reg frozen_q = 1'b0;
    reg snap_sel = 1'b0;
    integer capA_accept, capB_accept;

    always @(posedge clk) begin
        if (reset_n) begin
            // The RTL capture window starts at the ARM (wr_ptr/pre_count
            // reset there), so the model must reset its recording at the
            // arm too -- NOT at do_capture.  With PRE_MIN=0 a level-type
            // trigger (immediate) or a stale trigger level can accept
            // before do_capture's first push; resetting here keeps the
            // model aligned with the hardware window.
            if (dut.u_ila.arm) begin
                n_stored = 0;
                accept_n = -1;
            end
            if (dut.u_ila.trig_accept)
                accept_n = n_stored;
            if (dut.u_ila.wr_en) begin
                stream[n_stored] = sample_data;
                n_stored = n_stored + 1;
            end
            frozen_q <= dut.u_ila.frozen;
            if (dut.u_ila.frozen && !frozen_q) begin
                // two freezes per round: capture #1 then capture #2 (auto
                // re-arm); alternate the snapshot slot accordingly
                if (!snap_sel) capA_accept = accept_n;
                else           capB_accept = accept_n;
                snap_sel = ~snap_sel;
            end
        end
    end

    // ---- checks -------------------------------------------------------------
    task check32(input [31:0] got, input [31:0] exp, input [8*48-1:0] what);
        begin
            if (got !== exp) begin
                errors = errors + 1;
                $display("FAIL round %0d %0s: got %08X exp %08X",
                         round, what, got, exp);
            end
        end
    endtask

    // ---- JTAG helpers -------------------------------------------------------
    task select_ch(input [7:0] ch);
        begin
            ir_load(IR_ER2);
            dr_write8(8'h80 | ch);
            ir_load(IR_ER1);
        end
    endtask

    // control write: enable bit + {3'b111, arm, src[2:0]} (payload 0x70..0x77).
    // ~half the writes stretch the Update-DR level over 1..3 extra JTCK
    // edges (the dirtyJTAG fast path): the commit must still happen exactly
    // once, so the arm/source land as a single event.
    task ctl_write(input arm_bit, input [2:0] src);
        integer hold;
        begin
            ir_load(IR_ER2);
            rnd = $random(seed);
            if (rnd[8]) begin
                hold = 1 + (rnd[10:9] & 2'b11);
                dr_write8_stretch(8'h80 | {3'b111, arm_bit, src}, hold);
            end else begin
                dr_write8(8'h80 | {3'b111, arm_bit, src});
            end
            ir_load(IR_ER1);
        end
    endtask

    // One long ER1 scan of nwords*32 bits; each word must equal
    // stream[base + w].
    task dr_burst_check(input integer base, input integer nwords);
        integer w, k;
        reg [31:0] v;
        begin
            tck(1'b1, 1'b0);  // RTI -> Select-DR
            tck(1'b0, 1'b0);  // Select-DR -> Capture-DR
            tck(1'b0, 1'b0);  // capture edge
            for (w = 0; w < nwords; w = w + 1) begin
                v[0] = `JTAG_DUT.jtto1;
                for (k = 1; k < 32; k = k + 1) begin
                    tck((w == nwords-1) && (k == 31), 1'b0);
                    v[k] = `JTAG_DUT.jtto1;
                end
                check32(v, stream[base + w], "burst word");
                if (w != nwords-1) tck(1'b0, 1'b0);  // first bit of next word
            end
            tck(1'b1, 1'b0);  // Update-DR
            tck(1'b0, 1'b0);  // -> Run-Test/Idle
        end
    endtask

    // ---- sample drive -------------------------------------------------------
    // Each push stores a fresh unique value (next_val increments per store).
    task push_sample;
        begin
            @(negedge clk); sample_data = next_val; sample_valid = 1'b1;
            @(negedge clk); sample_valid = 1'b0;
            next_val = next_val + 32'd1;
        end
    endtask

    task drive_trigger_pulse(input use_alt);
        begin
            @(negedge clk);
            if (use_alt) trig_alt = 1'b1; else trigger = 1'b1;
            sample_valid = 1'b0;
            @(negedge clk);
            trigger = 1'b0; trig_alt = 1'b0;
        end
    endtask

    // Wait for frozen (bounded); returns 0 on timeout via errors.
    task wait_frozen;
        integer c;
        begin
            c = 0;
            while (!dut.u_ila.frozen && c < 600) begin
                @(posedge clk);
                c = c + 1;
            end
            if (!dut.u_ila.frozen) begin
                errors = errors + 1;
                $display("FAIL round %0d: never froze (src=%0d)",
                         round, cur_src);
            end
        end
    endtask

    // Wait for the post-burst auto re-arm to land (frozen falls).
    task wait_rearmed;
        integer c;
        begin
            c = 0;
            while (dut.u_ila.frozen && c < 200) begin
                @(posedge clk);
                c = c + 1;
            end
            if (dut.u_ila.frozen) begin
                errors = errors + 1;
                $display("FAIL round %0d: auto re-arm never landed", round);
            end
            repeat (6) @(posedge clk);   // ctl/arm sync settle
        end
    endtask

    // ---- one capture: drive samples until frozen, per current src -----------
    task do_capture;
        integer n_pre, n, i;
        begin
            // counters are reset by the monitor at the ARM (the RTL window
            // boundary); do_capture only drives samples
            case (cur_src)
                3'd0, 3'd1: begin
                    rnd = $random(seed);
                    if ((rnd % 5) == 0)
                        n_pre = DEPTH + (rnd % 8);      // saturate: clamp test
                    else
                        n_pre = PRE_MIN +
                                (rnd % (DEPTH - POST_LEN - PRE_MIN + 1));
                    for (i = 0; i < n_pre; i = i + 1)
                        push_sample;
                    drive_trigger_pulse(cur_src == 3'd1);
                    for (i = 0; i < POST_LEN + 2; i = i + 1)
                        push_sample;
                end
                default: begin
                    // immediate (2) fires at PRE_MIN stored, full (3) at
                    // DEPTH-POST_LEN: DEPTH+2 samples always suffice.
                    for (n = 0; n < DEPTH + 2; n = n + 1)
                        push_sample;
                end
            endcase
            wait_frozen;
        end
    endtask

    // ---- round state (declared before the tasks: iverilog binds by order) ---

    initial begin
        if (!$value$plusargs("SEED=%d", seed)) seed = 32'hC0FFEE;
        if (!$value$plusargs("ROUNDS=%d", rounds)) rounds = 12;
        seed0 = seed;

        for (i = 0; i < CHANNELS; i = i + 1) begin
            exp_probe[i] = $random(seed);
            probes[i*32 +: 32] = exp_probe[i];
        end

        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        tap_reset();
        #(2 * HALF);

        for (round = 0; round < rounds; round = round + 1) begin
            // ---- per-round random config --------------------------------
            rnd = $random(seed);
            src = rnd[1:0];
            do_decoy = (($random(seed) % 4) == 0);
            rnd = $random(seed);
            decoy_src = rnd[1:0];

            // arm + select the round's source
            ctl_write(1'b1, src);
            cur_src = src;
            repeat (6) @(posedge clk);   // ctl_src/ctl_arm sync to clk

            // ---- capture #1 ---------------------------------------------
            do_capture;
            pre_len = (accept_n > (DEPTH - POST_LEN)) ?
                      (DEPTH - POST_LEN) : accept_n;
            cap_len = pre_len + POST_LEN;
            base = capA_accept - pre_len;

            // ---- JTAG checks + burst readout -----------------------------
            rnd = $random(seed);
            ch = rnd % CHANNELS;
            select_ch(ch[7:0]);
            dr_read32(v32);
            check32(v32, exp_probe[ch], "user probe readback");

            select_ch(CH_STATUS);
            dr_read32(v32);
            check32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, cap_len[15:0]},
                    "ILA_STATUS fields");
            select_ch(CH_STATUS2);
            dr_read32(v32);
            check32(v32, {8'hA7, pre_len[15:0], 5'b00000, cur_src},
                    "ILA_STATUS2 fields");

            // decoy: source-only control write while FROZEN -- must change
            // ctl_src WITHOUT arming (capture stays frozen and readable, and
            // capture #2 below runs with the decoy source)
            if (do_decoy) begin
                ctl_write(1'b0, decoy_src);
                select_ch(CH_STATUS);
                dr_read32(v32);
                check32(v32[23], 1'b1, "decoy left ILA frozen");
                select_ch(CH_STATUS2);
                dr_read32(v32);
                check32(v32, {8'hA7, pre_len[15:0], 5'b00000, decoy_src},
                        "decoy src readback");
                cur_src = decoy_src;
            end

            // rewind + one long scan (host burst path)
            select_ch(CH_STATUS);
            dr_read32(v32);
            select_ch(CH_DATA);
            dr_burst_check(base, cap_len);

            // ---- capture #2: burst completion auto re-armed the ILA ------
            wait_rearmed;
            do_capture;
            pre_len2 = (capB_accept > (DEPTH - POST_LEN)) ?
                       (DEPTH - POST_LEN) : capB_accept;
            cap_len2 = pre_len2 + POST_LEN;
            base2 = capB_accept - pre_len2;

            select_ch(CH_STATUS);
            dr_read32(v32);
            check32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, cap_len2[15:0]},
                    "ILA_STATUS after auto re-arm");

            // rewind + one 32-bit ER1 access per word (host --slow path).
            // ~1 in 4 rounds goes through a TAP reset first (host recover
            // path): jrstn clears the channel register and IR but must leave
            // the frozen capture intact and readable.
            rnd = $random(seed);
            if (rnd[4:3] == 2'b00) begin
                tap_reset();
                #(2 * HALF);
                select_ch(CH_STATUS);
                dr_read32(v32);
                check32(v32, {8'hA6, 1'b1, 1'b1, 6'd0, cap_len2[15:0]},
                        "ILA_STATUS survives TAP reset");
            end
            select_ch(CH_STATUS);
            dr_read32(v32);
            select_ch(CH_DATA);
            for (i = 0; i < cap_len2; i = i + 1) begin
                dr_read32(v32);
                check32(v32, stream[base2 + i], "slow word");
            end
        end

        if (errors == 0)
            $display("RESULT: PASS ecp5_jtagg_ila_rand (%0d rounds DEPTH=%0d POST=%0d PRE=%0d CH=%0d seed=%0d)",
                     rounds, DEPTH, POST_LEN, PRE_MIN, CHANNELS, seed0);
        else begin
            $display("RESULT: FAIL ecp5_jtagg_ila_rand errors=%0d", errors);
            $fatal(1, "tb_ecp5_jtagg_ila_rand failed");
        end
        $finish;
    end

    initial begin
        #200000000;
        $display("RESULT: FAIL ecp5_jtagg_ila_rand timeout");
        $fatal(1, "tb_ecp5_jtagg_ila_rand failed");
    end
endmodule
