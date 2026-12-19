`default_nettype none
`timescale 1ns / 1ps

// ILA sample interface exported by `spdif_tx` for ecp5_jtagg_ila.
module tb_spdif_tx_ila;

    reg clk = 1'b0;
    reg reset_n = 1'b0;
    reg sample_valid = 1'b0;
    reg sample_ch = 1'b0;
    reg [15:0] sample_in = 16'h1234;

    wire sample_pop;
    wire spdif_out;
    wire underrun;
    wire [31:0] dbg_out_clip;
    wire [15:0] dbg_packed_sample;
    wire ila_sample_valid;
    wire [31:0] ila_sample_data;
    wire ila_trigger;

    integer errors = 0;

    always #5 clk = ~clk;

    spdif_tx #(
        .AUDIO_WIDTH(16),
        .VOLUME_GAIN_Q8(256),
        .C_FRAME_MODE(0),
        .CHANNEL_FROM_SAMPLE(1)
    ) dut (
        .clk(clk),
        .reset_n(reset_n),
        .sample_in(sample_in),
        .sample_valid(sample_valid),
        .sample_ch(sample_ch),
        .sample_pop(sample_pop),
        .spdif_out(spdif_out),
        .underrun(underrun),
        .dbg_out_clip(dbg_out_clip),
        .dbg_packed_sample(dbg_packed_sample),
        .ila_sample_valid(ila_sample_valid),
        .ila_sample_data(ila_sample_data),
        .ila_trigger(ila_trigger)
    );

    task automatic check(input [8*80-1:0] name, input cond);
        begin
            if (cond) begin
                $display("ok %0s", name);
            end else begin
                $display("ERROR %0s", name);
                errors = errors + 1;
            end
        end
    endtask

    initial begin
        repeat (4) @(posedge clk);
        @(negedge clk);
        reset_n = 1'b1;
        sample_valid = 1'b1;
        sample_ch = 1'b0;
        sample_in = 16'h1234;

        // sf_data_tx is packed at half_cnt==1; ILA samples at half_cnt==2.
        wait (dut.half_cnt == 6'd2);
        #1;

        check("ila_sample_valid half_cnt==2", ila_sample_valid == 1'b1);
        check("ila_sample_data carries sf_data_tx",
              ila_sample_data[27:0] == dut.sf_data_tx);
        check("ila flag nibble", ila_sample_data[31:28] ==
              {underrun, dut.cur_ch, sample_valid, 1'b0});
        check("ila_trigger is underrun", ila_trigger == underrun);
        check("half_cnt==2", dut.half_cnt == 6'd2);

        // ILA captures on the next posedge when half_cnt==2.
        @(posedge clk);
        #1;

        // Full 28-bit sf_data_tx, not only dbg_packed_sample[15:0].
        check("ila_sample_data full28", ila_sample_data[27:0] == dut.sf_data_tx);

        // sf_data_tx packing: parity, C, V=0, U=0, audio20, aux.
        check("full28 parity sf[27]==^sf[26:0]", dut.sf_data_tx[27] == (^dut.sf_data_tx[26:0]));
        check("full28 parity ^sf_data_tx==0", ^dut.sf_data_tx === 1'b0);
        check("full28 parity ila", ila_sample_data[27] == (^ila_sample_data[26:0]));
        check("full28 C", dut.sf_data_tx[26] == dut.c_bit);
        check("full28 V=0", dut.sf_data_tx[25] == 1'b0);
        check("full28 U=0", dut.sf_data_tx[24] == 1'b0);
        check("full28 audio20", dut.sf_data_tx[23:4] == dut.audio20);
        check("full28 aux", dut.sf_data_tx[3:0] == dut.aux);
        check("full28 sf_base", dut.sf_data_tx[26:0] == dut.sf_base[26:0]);
        check("audio20 sample", dut.audio20 == {16'h1234, 4'b0000});
        check("aux zero", dut.aux == 4'b0000);
        check("audio slice dbg", dbg_packed_sample == 16'h1234);
        check("sample_scaled slice", dbg_packed_sample == dut.g16.sample_scaled);
        check("sample_gain_r", dut.g16.sample_gain_r == 16'h1234);
        check("sample_in stable", dut.sample_in == 16'h1234);
        check("sample_valid", dut.sample_valid == 1'b1);
        check("sample_ch", dut.sample_ch == 1'b0);
        check("sample_pop not at half_cnt==2", sample_pop == 1'b0);

        // Preamble/channel/frame state are observable; not packed into sf_data_tx.
        check("PRE in range", dut.pre_tx <= 2'd2);
        check("PRE not reserved", dut.pre_tx != 2'd3);
        check("start_pre range", dut.start_pre <= 2'd2);
        check("start_pre not reserved", dut.start_pre != 2'd3);
        check("cur_ch", dut.cur_ch == dut.sample_ch);
        check("frame_cnt reset", dut.frame_cnt == 8'd0);
        check("tx_active", dut.tx_active == 1'b1);

        // `spdif_mismatch`/`spdif_pre` are in `spdif_debug`, not `spdif_tx`;
        // those are checked separately by `tb_spdif_debug`/`sim_debug`.
        // No audio output is modified by observation-only `u_ila`.

        if (errors == 0)
            $display("RESULT: PASS spdif_tx_ila full28 observation");
        else begin
            $display("RESULT: FAIL spdif_tx_ila errors=%0d", errors);
            $fatal(1, "tb_spdif_tx_ila failed");
        end
        $finish;
    end

endmodule

`default_nettype wire
