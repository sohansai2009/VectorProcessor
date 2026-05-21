// =============================================================================
//  File: vpu_sldu_tb.v
//  Description: Robust testbench for vpu_sldu
//  Tests: T1 SLIDEUP-2, T2 SLIDEDOWN-2, T3 slide-0 identity,
//         T4 SEW32 slide, T5 backpressure, T6 back-to-back instructions
// =============================================================================
`timescale 1ns/1ps

module vpu_sldu_tb;

    // =========================================================================
    // DUT Signals
    // =========================================================================
    reg         clk_i, rst_ni;

    reg         pe_req_valid_i;
    wire        pe_req_ready_o;
    reg  [2:0]  pe_opcode_i;
    reg  [4:0]  pe_vd_i;
    reg  [5:0]  pe_vl_i;
    reg  [5:0]  pe_vstart_i;
    reg  [2:0]  pe_sew_i;
    reg         pe_vm_i;
    reg  [4:0]  pe_vs1_i;
    reg         pe_use_vs1_i;
    reg  [2:0]  pe_eew_vs1_i;
    reg  [4:0]  pe_vs2_i;
    reg         pe_use_vs2_i;
    reg  [2:0]  pe_eew_vs2_i;
    reg  [63:0] pe_scalar_op_i;
    reg  [7:0]  pe_hazard_vs1_i;
    reg  [7:0]  pe_hazard_vs2_i;
    wire        pe_resp_valid_o;
    wire        pe_resp_exception_o;

    reg  [511:0] sldu_operand_i;
    reg  [7:0]   sldu_operand_valid_i;
    wire [7:0]   sldu_operand_ready_o;

    wire [7:0]   sldu_result_req_o;
    wire [39:0]  sldu_result_id_o;
    wire [63:0]  sldu_result_addr_o;
    wire [511:0] sldu_result_wdata_o;
    wire [63:0]  sldu_result_be_o;
    reg  [7:0]   sldu_result_gnt_i;
    reg  [7:0]   sldu_result_final_gnt_i;

    // =========================================================================
    // DUT Instantiation
    // =========================================================================
    vpu_sldu uut (
        .clk_i(clk_i), .rst_ni(rst_ni),
        .pe_req_valid_i(pe_req_valid_i), .pe_req_ready_o(pe_req_ready_o),
        .pe_opcode_i(pe_opcode_i),       .pe_vd_i(pe_vd_i),
        .pe_vl_i(pe_vl_i),               .pe_vstart_i(pe_vstart_i),
        .pe_sew_i(pe_sew_i),             .pe_vm_i(pe_vm_i),
        .pe_vs1_i(pe_vs1_i),             .pe_use_vs1_i(pe_use_vs1_i),
        .pe_eew_vs1_i(pe_eew_vs1_i),
        .pe_vs2_i(pe_vs2_i),             .pe_use_vs2_i(pe_use_vs2_i),
        .pe_eew_vs2_i(pe_eew_vs2_i),
        .pe_scalar_op_i(pe_scalar_op_i),
        .pe_hazard_vs1_i(pe_hazard_vs1_i), .pe_hazard_vs2_i(pe_hazard_vs2_i),
        .pe_resp_valid_o(pe_resp_valid_o), .pe_resp_exception_o(pe_resp_exception_o),
        .sldu_operand_i(sldu_operand_i),
        .sldu_operand_valid_i(sldu_operand_valid_i),
        .sldu_operand_ready_o(sldu_operand_ready_o),
        .sldu_result_req_o(sldu_result_req_o),
        .sldu_result_id_o(sldu_result_id_o),
        .sldu_result_addr_o(sldu_result_addr_o),
        .sldu_result_wdata_o(sldu_result_wdata_o),
        .sldu_result_be_o(sldu_result_be_o),
        .sldu_result_gnt_i(sldu_result_gnt_i),
        .sldu_result_final_gnt_i(sldu_result_final_gnt_i),
        .sldu_mux_sel_o(), .sldu_red_valid_o(),
        .mask_i(64'd0), .mask_valid_i(8'd0), .mask_ready_o(),
        .sldu_alu_req_valid_i(8'd0), .sldu_alu_valid_o(),
        .sldu_alu_ready_o(),          .sldu_alu_gnt_i(8'd0),
        .sldu_mfpu_req_valid_i(8'd0), .sldu_mfpu_valid_o(),
        .sldu_mfpu_ready_o(),         .sldu_mfpu_gnt_i(8'd0)
    );

    always #5 clk_i = ~clk_i;

    // =========================================================================
    // Pass / Fail Tracking
    // =========================================================================
    integer pass_cnt, fail_cnt;

    task check_val;
        input [63:0] actual;
        input [63:0] expected;
        input [31:0] tnum;
        input [31:0] cnum;
    begin
        if (actual === expected) begin
            $display("    [T%0d.%0d] PASS  got %h", tnum, cnum, actual);
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("    [T%0d.%0d] FAIL  got %h  expected %h", tnum, cnum, actual, expected);
            fail_cnt = fail_cnt + 1;
        end
    end
    endtask

    // =========================================================================
    // Helper Tasks
    // =========================================================================
    task init_signals;
    begin
        pe_req_valid_i          = 0; pe_opcode_i      = 0;
        pe_vd_i                 = 0; pe_vl_i          = 0;
        pe_vstart_i             = 0; pe_sew_i         = 0;
        pe_vm_i                 = 0; pe_vs1_i         = 0;
        pe_use_vs1_i            = 0; pe_eew_vs1_i     = 0;
        pe_vs2_i                = 0; pe_use_vs2_i     = 0;
        pe_eew_vs2_i            = 0; pe_scalar_op_i   = 0;
        pe_hazard_vs1_i         = 0; pe_hazard_vs2_i  = 0;
        sldu_operand_i          = 0; sldu_operand_valid_i     = 0;
        sldu_result_gnt_i       = 8'hFF;
        sldu_result_final_gnt_i = 8'hFF;
    end
    endtask

    // Issue instruction; FSM must be in ST_IDLE before calling
    task issue_req;
        input [2:0]  opcode;
        input [63:0] scalar_op;
        input [2:0]  sew;
        input [4:0]  vd;
    begin
        @(posedge clk_i); #1;
        pe_req_valid_i = 1; pe_opcode_i = opcode;
        pe_scalar_op_i = scalar_op; pe_sew_i = sew; pe_vd_i = vd;
        @(posedge clk_i); #1;   // FSM latches: IDLE -> ST_WAIT_OP
        pe_req_valid_i = 0;
    end
    endtask

    // Drive operand data; FSM must be in ST_WAIT_OP before calling
    task provide_operand;
        input [511:0] operand;
    begin
        sldu_operand_i       = operand;
        sldu_operand_valid_i = 8'hFF;
        @(posedge clk_i); #1;   // FSM latches: ST_WAIT_OP -> ST_WRITEBACK
        sldu_operand_valid_i = 0;
    end
    endtask

    // Grant writeback (with optional stall cycles); FSM must be in ST_WRITEBACK
    task grant_writeback;
        input integer stall_cycles;
    begin
        if (stall_cycles > 0) begin
            sldu_result_gnt_i = 8'h00;
            repeat(stall_cycles) @(posedge clk_i);
            #1;
        end
        sldu_result_gnt_i = 8'hFF;
        wait(pe_resp_valid_o);   // combinational: fires this cycle
        @(posedge clk_i); #1;   // FSM latches: ST_WRITEBACK -> ST_IDLE
    end
    endtask

    // =========================================================================
    // Test Operands
    // =========================================================================
    reg [511:0] operand;

    initial begin
        pass_cnt = 0; fail_cnt = 0;
        clk_i = 0; rst_ni = 0;
        init_signals();

        $display("\n================================================================");
        $display("  vpu_sldu Testbench — 6 Tests");
        $display("================================================================");

        repeat(4) @(posedge clk_i);
        rst_ni = 1;
        repeat(2) @(posedge clk_i);

        // Standard 8-lane operand used in most tests
        operand[63:0]    = 64'hAAAA_AAAA_AAAA_AAA0; // lane 0
        operand[127:64]  = 64'hBBBB_BBBB_BBBB_BBB1; // lane 1
        operand[191:128] = 64'hCCCC_CCCC_CCCC_CCC2; // lane 2
        operand[255:192] = 64'hDDDD_DDDD_DDDD_DDD3; // lane 3
        operand[319:256] = 64'hEEEE_EEEE_EEEE_EEE4; // lane 4
        operand[383:320] = 64'hFFFF_FFFF_FFFF_FFF5; // lane 5
        operand[447:384] = 64'h6666_6666_6666_6666; // lane 6
        operand[511:448] = 64'h7777_7777_7777_7777; // lane 7

        // ==================================================================
        // T1: VSLIDEUP by 2 elements, SEW=64
        //   bit_shift = 2*64 = 128
        //   result = double_window[(512-128)+:512]  where dw={operand,zeros}
        //   lane[i] = lane[i-2] for i>=2;  lane[0,1] = 0
        // ==================================================================
        $display("\n[T1] VSLIDEUP by 2 elements, SEW=64b  (opcode=001, scalar=2, sew=011)");
        issue_req(3'b001, 64'd2, 3'b011, 5'd10);
        provide_operand(operand);
        grant_writeback(0);

        check_val(sldu_result_wdata_o[63:0],    64'h0,                    1, 1); // lane0=0
        check_val(sldu_result_wdata_o[127:64],  64'h0,                    1, 2); // lane1=0
        check_val(sldu_result_wdata_o[191:128], 64'hAAAA_AAAA_AAAA_AAA0, 1, 3); // lane2=old lane0
        check_val(sldu_result_wdata_o[255:192], 64'hBBBB_BBBB_BBBB_BBB1, 1, 4); // lane3=old lane1
        check_val(sldu_result_wdata_o[511:448], 64'hFFFF_FFFF_FFFF_FFF5, 1, 5); // lane7=old lane5
        check_val({59'h0, sldu_result_id_o[4:0]}, {59'h0, 5'd10},         1, 6); // vd=v10

        // ==================================================================
        // T2: VSLIDEDOWN by 2 elements, SEW=64
        //   bit_shift = 128
        //   result = double_window[128+:512]  where dw={zeros,operand}
        //   lane[i] = lane[i+2] for i<=5;  lane[6,7] = 0
        // ==================================================================
        $display("\n[T2] VSLIDEDOWN by 2 elements, SEW=64b  (opcode=010, scalar=2, sew=011)");
        issue_req(3'b010, 64'd2, 3'b011, 5'd5);
        provide_operand(operand);
        grant_writeback(0);

        check_val(sldu_result_wdata_o[63:0],    64'hCCCC_CCCC_CCCC_CCC2, 2, 1); // lane0=old lane2
        check_val(sldu_result_wdata_o[127:64],  64'hDDDD_DDDD_DDDD_DDD3, 2, 2); // lane1=old lane3
        check_val(sldu_result_wdata_o[319:256], 64'h7777_7777_7777_7777, 2, 3); // lane5=old lane7
        check_val(sldu_result_wdata_o[447:384], 64'h0,                   2, 4); // lane6=0
        check_val(sldu_result_wdata_o[511:448], 64'h0,                   2, 5); // lane7=0
        check_val({59'h0, sldu_result_id_o[4:0]}, {59'h0, 5'd5},          2, 6); // vd=v5

        // ==================================================================
        // T3: VSLIDEUP by 0 — identity (no shift)
        //   bit_shift = 0
        //   result = double_window[512+:512] = operand_i  (exact passthrough)
        // ==================================================================
        $display("\n[T3] VSLIDEUP by 0 — identity/passthrough  (scalar=0)");
        issue_req(3'b001, 64'd0, 3'b011, 5'd1);
        provide_operand(operand);
        grant_writeback(0);

        check_val(sldu_result_wdata_o[63:0],    64'hAAAA_AAAA_AAAA_AAA0, 3, 1); // lane0 unchanged
        check_val(sldu_result_wdata_o[127:64],  64'hBBBB_BBBB_BBBB_BBB1, 3, 2); // lane1 unchanged
        check_val(sldu_result_wdata_o[511:448], 64'h7777_7777_7777_7777, 3, 3); // lane7 unchanged

        // ==================================================================
        // T4: VSLIDEUP by 1 element, SEW=32
        //   sew_shift_amt = 3+2 = 5;  bit_shift = 1<<5 = 32
        //   result = double_window[(512-32)+:512]
        //   result[31:0]=0, result[63:32]=op[31:0], result[95:64]=op[63:32] ...
        // ==================================================================
        $display("\n[T4] VSLIDEUP by 1 element, SEW=32b  (opcode=001, scalar=1, sew=010)");
        operand[63:0]    = 64'h0000_0002_0000_0001; // lane0: upper_elem=2, lower_elem=1
        operand[127:64]  = 64'h0000_0004_0000_0003;
        operand[191:128] = 64'h0000_0006_0000_0005;
        operand[255:192] = 64'h0000_0008_0000_0007;
        operand[319:256] = 64'h0000_000A_0000_0009;
        operand[383:320] = 64'h0000_000C_0000_000B;
        operand[447:384] = 64'h0000_000E_0000_000D;
        operand[511:448] = 64'h0000_0010_0000_000F;

        issue_req(3'b001, 64'd1, 3'b010, 5'd3);
        provide_operand(operand);
        grant_writeback(0);

        // result[31:0]=0(zero-fill), result[63:32]=op[31:0]=0x0000_0001
        check_val(sldu_result_wdata_o[63:0],   64'h0000_0001_0000_0000, 4, 1);
        // result[95:64]=op[63:32]=0x0000_0002, result[127:96]=op[95:64]=0x0000_0003
        check_val(sldu_result_wdata_o[127:64], 64'h0000_0003_0000_0002, 4, 2);

        // ==================================================================
        // T5: Backpressure — grant held LOW for 3 cycles
        //   FSM must stay in ST_WRITEBACK, result_req must remain high
        //   SLIDEUP by 1, SEW=64: result[63:0]=0, result[127:64]=lane0_data
        // ==================================================================
        $display("\n[T5] Backpressure — grant held low 3 cycles, then released");
        operand[63:0]    = 64'hDEAD_BEEF_CAFE_BABE;
        operand[127:64]  = 64'h1234_5678_9ABC_DEF0;
        operand[191:128] = 64'h0; operand[255:192] = 64'h0;
        operand[319:256] = 64'h0; operand[383:320] = 64'h0;
        operand[447:384] = 64'h0; operand[511:448] = 64'h0;

        issue_req(3'b001, 64'd1, 3'b011, 5'd7);
        provide_operand(operand);
        // FSM is now in ST_WRITEBACK; manually stall grant and verify req stays high
        sldu_result_gnt_i = 8'h00;
        repeat(3) begin
            @(posedge clk_i); #1;
            check_val({63'h0, sldu_result_req_o[0]}, 64'h1, 5, 1); // req held high
        end
        sldu_result_gnt_i = 8'hFF;
        wait(pe_resp_valid_o);
        // Verify data is still intact after stall
        check_val(sldu_result_wdata_o[63:0],   64'h0,                   5, 2); // lane0=0
        check_val(sldu_result_wdata_o[127:64], 64'hDEAD_BEEF_CAFE_BABE, 5, 3); // lane1=old lane0
        @(posedge clk_i); #1;

        // ==================================================================
        // T6: Back-to-back instructions — FSM must return to IDLE between them
        //   Instr1: SLIDEUP  by 1, SEW=64  → lane[1]=lane[0], lane[0]=0
        //   Instr2: SLIDEDOWN by 1, SEW=64 → lane[0]=lane[1], lane[7]=0
        //   slide_buf_q is cleared when FSM enters ST_IDLE with new pe_req
        // ==================================================================
        $display("\n[T6] Back-to-back: VSLIDEUP then VSLIDEDOWN  (same operand)");
        operand[63:0]    = 64'hAAAA_AAAA_AAAA_AAA0;
        operand[127:64]  = 64'hBBBB_BBBB_BBBB_BBB1;
        operand[191:128] = 64'hCCCC_CCCC_CCCC_CCC2;
        operand[255:192] = 64'hDDDD_DDDD_DDDD_DDD3;
        operand[319:256] = 64'hEEEE_EEEE_EEEE_EEE4;
        operand[383:320] = 64'hFFFF_FFFF_FFFF_FFF5;
        operand[447:384] = 64'h6666_6666_6666_6666;
        operand[511:448] = 64'h7777_7777_7777_7777;

        issue_req(3'b001, 64'd1, 3'b011, 5'd2);
        provide_operand(operand);
        grant_writeback(0);
        check_val(sldu_result_wdata_o[63:0],   64'h0,                    6, 1); // lane0=0
        check_val(sldu_result_wdata_o[127:64], 64'hAAAA_AAAA_AAAA_AAA0, 6, 2); // lane1=old lane0

        issue_req(3'b010, 64'd1, 3'b011, 5'd3); // slide_buf cleared on this new req
        provide_operand(operand);
        grant_writeback(0);
        check_val(sldu_result_wdata_o[63:0],   64'hBBBB_BBBB_BBBB_BBB1, 6, 3); // lane0=old lane1
        check_val(sldu_result_wdata_o[511:448], 64'h0,                   6, 4); // lane7=0

        // ==================================================================
        // Final Report
        // ==================================================================
        repeat(4) @(posedge clk_i);
        $display("\n================================================================");
        $display("  RESULTS: %0d PASSED  /  %0d FAILED", pass_cnt, fail_cnt);
        $display("================================================================\n");
        $finish;
    end

    initial begin
        $dumpfile("vpu_sldu_tb.vcd");
        $dumpvars(0, vpu_sldu_tb);
    end

endmodule
