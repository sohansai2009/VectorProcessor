// =============================================================================
// TESTBENCH: vpu_operand_requester_tb.v
//
// Tests:
//   READ PATH
//   T1 : Single queue request — VRF read address and opqueue_cmd correct
//   T2 : Round-robin arbitration — Q0+Q1 simultaneous, served alternately
//   T3 : WAW hazard — request blocked when hazard bit matches
//   T4 : Opqueue backpressure — operand_issued_o suppressed when ready=0
//   T5 : All 4 queues simultaneously — round-robin across all 4
//
//   WRITE PATH
//   T6 : ALU writeback — VRF write, grant issued, correct address/data
//   T7 : MFPU writeback — VRF write, correct grant
//   T8 : VFPU writeback — VRF write, correct grant
//   T9 : ALU + MFPU simultaneous — ALU wins priority, MFPU waits
//   T10: Full priority chain — ALU > MFPU > VFPU > MASKU > SLDU > LDU
//
//   FLUSH
//   T11: lsu_ex_flush_i forwarded to lsu_ex_flush_o
// =============================================================================

`timescale 1ns / 1ps

module vpu_operand_requester_tb;

  // =========================================================================
  // Parameters
  // =========================================================================
  parameter NrLanes         = 8;
  parameter NrBanks         = 1;
  parameter NrOperandQueues = 4;
  parameter NrVInsn         = 16;
  parameter ELEM_W          = 64;
  parameter ADDR_W          = 8;
  parameter LOG_VL          = 6;

  // =========================================================================
  // DUT ports
  // =========================================================================
  reg clk;
  reg rst_n;

  // Read path
  reg [NrVInsn-1:0]              global_hazard_table_i;
  reg [NrOperandQueues-1:0]      operand_request_valid_i;
  wire [NrOperandQueues-1:0]     operand_request_ready_o;

  reg [NrOperandQueues*4-1:0]       operand_req_id_i;
  reg [NrOperandQueues*5-1:0]       operand_req_vs_i;
  reg [NrOperandQueues-1:0]         operand_req_scale_vl_i;
  reg [NrOperandQueues*2-1:0]       operand_req_cvt_resize_i;
  reg [NrOperandQueues-1:0]         operand_req_is_reduct_i;
  reg [NrOperandQueues-1:0]         operand_req_is_slide_i;
  reg [NrOperandQueues*3-1:0]       operand_req_eew_i;
  reg [NrOperandQueues*2-1:0]       operand_req_conv_i;
  reg [NrOperandQueues*3-1:0]       operand_req_target_fu_i;
  reg [NrOperandQueues*9-1:0]       operand_req_vtype_i;
  reg [NrOperandQueues*LOG_VL-1:0]  operand_req_vl_i;
  reg [NrOperandQueues*LOG_VL-1:0]  operand_req_vstart_i;
  reg [NrOperandQueues*NrVInsn-1:0] operand_req_hazard_i;

  reg  lsu_ex_flush_i;
  wire lsu_ex_flush_o;

  // VRF interface
  wire                  vrf_req_o;
  wire [ADDR_W-1:0]     vrf_addr_o;
  wire                  vrf_wen_o;
  wire [ELEM_W-1:0]     vrf_wdata_o;
  wire [ELEM_W/8-1:0]   vrf_be_o;
  wire [3:0]            vrf_tgt_opqueue_o;

  // Opqueue command interface
  wire [NrOperandQueues-1:0]        operand_issued_o;
  reg  [NrOperandQueues-1:0]        operand_queue_ready_i;
  wire [NrOperandQueues*4-1:0]      opqueue_cmd_id_o;
  wire [NrOperandQueues*3-1:0]      opqueue_cmd_eew_o;
  wire [NrOperandQueues*LOG_VL-1:0] opqueue_cmd_elem_count_o;
  wire [NrOperandQueues*2-1:0]      opqueue_cmd_conv_o;
  wire [NrOperandQueues*2-1:0]      opqueue_cmd_ntr_red_o;
  wire [NrOperandQueues-1:0]        opqueue_cmd_is_reduct_o;
  wire [NrOperandQueues*3-1:0]      opqueue_cmd_target_fu_o;
  wire [NrOperandQueues-1:0]        opqueue_cmd_valid_o;

  // Writeback interfaces
  reg               alu_result_req_i;
  reg  [3:0]        alu_result_id_i;
  reg  [ADDR_W-1:0] alu_result_addr_i;
  reg  [ELEM_W-1:0] alu_result_wdata_i;
  reg  [ELEM_W/8-1:0] alu_result_be_i;
  wire              alu_result_gnt_o;

  reg               mfpu_result_req_i;
  reg  [3:0]        mfpu_result_id_i;
  reg  [ADDR_W-1:0] mfpu_result_addr_i;
  reg  [ELEM_W-1:0] mfpu_result_wdata_i;
  reg  [ELEM_W/8-1:0] mfpu_result_be_i;
  wire              mfpu_result_gnt_o;

  reg               vfpu_result_req_i;
  reg  [3:0]        vfpu_result_id_i;
  reg  [ADDR_W-1:0] vfpu_result_addr_i;
  reg  [ELEM_W-1:0] vfpu_result_wdata_i;
  reg  [ELEM_W/8-1:0] vfpu_result_be_i;
  wire              vfpu_result_gnt_o;

  reg               masku_result_req_i;
  reg  [4:0]        masku_result_id_i;   // 5-bit
  reg  [ADDR_W-1:0] masku_result_addr_i;
  reg  [ELEM_W-1:0] masku_result_wdata_i;
  reg  [ELEM_W/8-1:0] masku_result_be_i;
  wire              masku_result_gnt_o;
  wire              masku_result_final_gnt_o;

  reg               sldu_result_req_i;
  reg  [4:0]        sldu_result_id_i;    // 5-bit
  reg  [ADDR_W-1:0] sldu_result_addr_i;
  reg  [ELEM_W-1:0] sldu_result_wdata_i;
  reg  [ELEM_W/8-1:0] sldu_result_be_i;
  wire              sldu_result_gnt_o;
  wire              sldu_result_final_gnt_o;

  reg               ldu_result_req_i;
  reg  [3:0]        ldu_result_id_i;
  reg  [ADDR_W-1:0] ldu_result_addr_i;
  reg  [ELEM_W-1:0] ldu_result_wdata_i;
  reg  [ELEM_W/8-1:0] ldu_result_be_i;
  wire              ldu_result_gnt_o;
  wire              ldu_result_final_gnt_o;

  // =========================================================================
  // DUT instantiation
  // =========================================================================
  vpu_operand_requester #(
    .NrLanes         (NrLanes),
    .NrBanks         (NrBanks),
    .NrOperandQueues (NrOperandQueues),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .ADDR_W          (ADDR_W),
    .LOG_VL          (LOG_VL)
  ) dut (
    .clk_i                    (clk),
    .rst_ni                   (rst_n),
    .global_hazard_table_i    (global_hazard_table_i),
    .operand_request_valid_i  (operand_request_valid_i),
    .operand_request_ready_o  (operand_request_ready_o),
    .operand_req_id_i         (operand_req_id_i),
    .operand_req_vs_i         (operand_req_vs_i),
    .operand_req_scale_vl_i   (operand_req_scale_vl_i),
    .operand_req_cvt_resize_i (operand_req_cvt_resize_i),
    .operand_req_is_reduct_i  (operand_req_is_reduct_i),
    .operand_req_is_slide_i   (operand_req_is_slide_i),
    .operand_req_eew_i        (operand_req_eew_i),
    .operand_req_conv_i       (operand_req_conv_i),
    .operand_req_target_fu_i  (operand_req_target_fu_i),
    .operand_req_vtype_i      (operand_req_vtype_i),
    .operand_req_vl_i         (operand_req_vl_i),
    .operand_req_vstart_i     (operand_req_vstart_i),
    .operand_req_hazard_i     (operand_req_hazard_i),
    .lsu_ex_flush_i           (lsu_ex_flush_i),
    .lsu_ex_flush_o           (lsu_ex_flush_o),
    .vrf_req_o                (vrf_req_o),
    .vrf_addr_o               (vrf_addr_o),
    .vrf_wen_o                (vrf_wen_o),
    .vrf_wdata_o              (vrf_wdata_o),
    .vrf_be_o                 (vrf_be_o),
    .vrf_tgt_opqueue_o        (vrf_tgt_opqueue_o),
    .operand_issued_o         (operand_issued_o),
    .operand_queue_ready_i    (operand_queue_ready_i),
    .opqueue_cmd_id_o         (opqueue_cmd_id_o),
    .opqueue_cmd_eew_o        (opqueue_cmd_eew_o),
    .opqueue_cmd_elem_count_o (opqueue_cmd_elem_count_o),
    .opqueue_cmd_conv_o       (opqueue_cmd_conv_o),
    .opqueue_cmd_ntr_red_o    (opqueue_cmd_ntr_red_o),
    .opqueue_cmd_is_reduct_o  (opqueue_cmd_is_reduct_o),
    .opqueue_cmd_target_fu_o  (opqueue_cmd_target_fu_o),
    .opqueue_cmd_valid_o      (opqueue_cmd_valid_o),
    .alu_result_req_i         (alu_result_req_i),
    .alu_result_id_i          (alu_result_id_i),
    .alu_result_addr_i        (alu_result_addr_i),
    .alu_result_wdata_i       (alu_result_wdata_i),
    .alu_result_be_i          (alu_result_be_i),
    .alu_result_gnt_o         (alu_result_gnt_o),
    .mfpu_result_req_i        (mfpu_result_req_i),
    .mfpu_result_id_i         (mfpu_result_id_i),
    .mfpu_result_addr_i       (mfpu_result_addr_i),
    .mfpu_result_wdata_i      (mfpu_result_wdata_i),
    .mfpu_result_be_i         (mfpu_result_be_i),
    .mfpu_result_gnt_o        (mfpu_result_gnt_o),
    .vfpu_result_req_i        (vfpu_result_req_i),
    .vfpu_result_id_i         (vfpu_result_id_i),
    .vfpu_result_addr_i       (vfpu_result_addr_i),
    .vfpu_result_wdata_i      (vfpu_result_wdata_i),
    .vfpu_result_be_i         (vfpu_result_be_i),
    .vfpu_result_gnt_o        (vfpu_result_gnt_o),
    .masku_result_req_i       (masku_result_req_i),
    .masku_result_id_i        (masku_result_id_i),
    .masku_result_addr_i      (masku_result_addr_i),
    .masku_result_wdata_i     (masku_result_wdata_i),
    .masku_result_be_i        (masku_result_be_i),
    .masku_result_gnt_o       (masku_result_gnt_o),
    .masku_result_final_gnt_o (masku_result_final_gnt_o),
    .sldu_result_req_i        (sldu_result_req_i),
    .sldu_result_id_i         (sldu_result_id_i),
    .sldu_result_addr_i       (sldu_result_addr_i),
    .sldu_result_wdata_i      (sldu_result_wdata_i),
    .sldu_result_be_i         (sldu_result_be_i),
    .sldu_result_gnt_o        (sldu_result_gnt_o),
    .sldu_result_final_gnt_o  (sldu_result_final_gnt_o),
    .ldu_result_req_i         (ldu_result_req_i),
    .ldu_result_id_i          (ldu_result_id_i),
    .ldu_result_addr_i        (ldu_result_addr_i),
    .ldu_result_wdata_i       (ldu_result_wdata_i),
    .ldu_result_be_i          (ldu_result_be_i),
    .ldu_result_gnt_o         (ldu_result_gnt_o),
    .ldu_result_final_gnt_o   (ldu_result_final_gnt_o)
  );

  // =========================================================================
  // Clock
  // =========================================================================
  initial clk = 1'b0;
  always #5 clk = ~clk;

  // =========================================================================
  // Score tracking
  // =========================================================================
  integer pass_cnt;
  integer fail_cnt;

  task check;
    input        cond;
    input [127:0] msg;
    begin
      if (cond) begin
        $display("    PASS: %s", msg);
        pass_cnt = pass_cnt + 1;
      end else begin
        $display("    FAIL: %s", msg);
        fail_cnt = fail_cnt + 1;
      end
    end
  endtask

  // =========================================================================
  // Helper: clear all inputs to idle
  // =========================================================================
  task clear_all;
    begin
      operand_request_valid_i  = 4'b0000;
      operand_queue_ready_i    = 4'b1111;
      global_hazard_table_i    = 16'b0;
      operand_req_id_i         = 0;
      operand_req_vs_i         = 0;
      operand_req_scale_vl_i   = 0;
      operand_req_cvt_resize_i = 0;
      operand_req_is_reduct_i  = 0;
      operand_req_is_slide_i   = 0;
      operand_req_eew_i        = 0;
      operand_req_conv_i       = 0;
      operand_req_target_fu_i  = 0;
      operand_req_vtype_i      = 0;
      operand_req_vl_i         = 0;
      operand_req_vstart_i     = 0;
      operand_req_hazard_i     = 0;
      lsu_ex_flush_i           = 1'b0;
      alu_result_req_i         = 1'b0;
      mfpu_result_req_i        = 1'b0;
      vfpu_result_req_i        = 1'b0;
      masku_result_req_i       = 1'b0;
      sldu_result_req_i        = 1'b0;
      ldu_result_req_i         = 1'b0;
      alu_result_addr_i        = 0;
      alu_result_wdata_i       = 0;
      alu_result_be_i          = 0;
      mfpu_result_addr_i       = 0;
      mfpu_result_wdata_i      = 0;
      mfpu_result_be_i         = 0;
      vfpu_result_addr_i       = 0;
      vfpu_result_wdata_i      = 0;
      vfpu_result_be_i         = 0;
      masku_result_addr_i      = 0;
      masku_result_wdata_i     = 0;
      masku_result_be_i        = 0;
      sldu_result_addr_i       = 0;
      sldu_result_wdata_i      = 0;
      sldu_result_be_i         = 0;
      ldu_result_addr_i        = 0;
      ldu_result_wdata_i       = 0;
      ldu_result_be_i          = 0;
    end
  endtask

  // =========================================================================
  // Helper: drive a single operand request on queue q
  //   vs_reg    : source register number (VRF address = vs_reg << 3)
  //   target_fu : 3-bit FU encoding
  //   eew       : element width encoding
  //   vl        : vector length
  // =========================================================================
  task drive_read_req;
    input [1:0]         q;
    input [4:0]         vs_reg;
    input [2:0]         target_fu;
    input [2:0]         eew;
    input [LOG_VL-1:0]  vl;
    begin
      operand_request_valid_i[q]          = 1'b1;
      operand_req_vs_i[q*5 +: 5]         = vs_reg;
      operand_req_target_fu_i[q*3 +: 3]  = target_fu;
      operand_req_eew_i[q*3 +: 3]        = eew;
      operand_req_vl_i[q*LOG_VL +: LOG_VL] = vl;
    end
  endtask

  // =========================================================================
  // MAIN TEST SEQUENCE
  // =========================================================================
  initial begin
    pass_cnt = 0;
    fail_cnt = 0;

    $display("=============================================================");
    $display("  VPU_OPERAND_REQUESTER Testbench");
    $display("=============================================================");

    // Reset
    clear_all();
    rst_n = 1'b0;
    @(posedge clk); @(posedge clk);
    rst_n = 1'b1;
    @(posedge clk);

    // =================================================================
    // T1: Single queue request — VRF address and opqueue_cmd correct
    //     Q0 requests VS reg 5 (address = 5<<3 = 0x28), target=ALU(0)
    // =================================================================
    $display("\n--- T1: Single queue read request (Q0, VS=5, ALU) ---");
    clear_all();
    drive_read_req(0, 5'h05, 3'd0 /*ALU*/, 3'd3 /*SEW64*/, 6'd8);
    @(posedge clk); #1;

    check(vrf_req_o == 1'b1,       "vrf_req_o asserted");
    check(vrf_wen_o == 1'b0,       "vrf_wen_o=0 (READ, not write)");
    check(vrf_addr_o == 8'h28,     "vrf_addr_o = VS5<<3 = 0x28");
    check(operand_issued_o[0] == 1'b1, "operand_issued_o[0] pulsed");
    check(operand_issued_o[3:1] == 3'b000, "other queues not issued");
    check(opqueue_cmd_target_fu_o[2:0] == 3'd0, "target_fu=ALU forwarded");
    check(opqueue_cmd_elem_count_o[LOG_VL-1:0] == 6'd8, "vl=8 forwarded");
    operand_request_valid_i = 4'b0;
    @(posedge clk);

    // =================================================================
    // T2: Round-robin arbitration — Q0 and Q1 both request
    //     Cycle 1: Q0 should be served first (rr_pointer starts at 0)
    //     Cycle 2: Q1 should be served next (rr_pointer advances to 1)
    // =================================================================
    $display("\n--- T2: Round-robin arbitration (Q0 + Q1 simultaneous) ---");
    clear_all();
    drive_read_req(0, 5'h02, 3'd0, 3'd3, 6'd4);
    drive_read_req(1, 5'h03, 3'd0, 3'd3, 6'd4);
    @(posedge clk); #1;

    check(operand_issued_o[0] == 1'b1, "Cycle1: Q0 served first (rr=0)");
    check(operand_issued_o[1] == 1'b0, "Cycle1: Q1 waits");
    @(posedge clk); #1;

    check(operand_issued_o[1] == 1'b1, "Cycle2: Q1 served next (rr advanced)");
    check(operand_issued_o[0] == 1'b0, "Cycle2: Q0 not re-issued");
    operand_request_valid_i = 4'b0;
    @(posedge clk);

    // =================================================================
    // T3: WAW hazard blocks request
    //     Set hazard bit 2 in global table; Q0's hazard mask also has bit 2
    //     → operand_can_issue=0 → no vrf_req, no operand_issued
    // =================================================================
    $display("\n--- T3: WAW hazard detection blocks request ---");
    clear_all();
    global_hazard_table_i           = 16'h0004;  // bit 2 in-flight
    operand_req_hazard_i[NrVInsn-1:0] = 16'h0004;  // Q0 depends on bit 2
    drive_read_req(0, 5'h07, 3'd0, 3'd3, 6'd4);
    @(posedge clk); #1;

    check(vrf_req_o == 1'b0,           "vrf_req_o suppressed by WAW hazard");
    check(operand_issued_o[0] == 1'b0, "operand_issued_o[0]=0 (hazard stall)");
    check(operand_request_ready_o[0] == 1'b0, "ready_o=0 while hazard active");

    // Clear hazard → should proceed
    global_hazard_table_i = 16'h0000;
    @(posedge clk); #1;
    check(vrf_req_o == 1'b1,           "vrf_req_o fires after hazard cleared");
    check(operand_issued_o[0] == 1'b1, "operand_issued_o[0]=1 after hazard cleared");
    operand_request_valid_i = 4'b0;
    @(posedge clk);

    // =================================================================
    // T4: Opqueue backpressure — opqueue_ready=0 blocks operand_issued
    //     Q0 requests but its opqueue reports full (ready=0)
    // =================================================================
    $display("\n--- T4: Opqueue backpressure (queue full) ---");
    clear_all();
    operand_queue_ready_i = 4'b1110;  // Q0 NOT ready
    drive_read_req(0, 5'h01, 3'd0, 3'd3, 6'd4);
    @(posedge clk); #1;

    check(operand_issued_o[0] == 1'b0,      "operand_issued_o[0]=0 (opqueue full)");
    check(operand_request_ready_o[0] == 1'b0, "request_ready[0]=0 fed back to sequencer");
    check(vrf_req_o == 1'b0,                "vrf_req_o suppressed");

    // Release backpressure
    operand_queue_ready_i = 4'b1111;
    @(posedge clk); #1;
    check(operand_issued_o[0] == 1'b1, "operand_issued_o[0]=1 after queue ready");
    operand_request_valid_i = 4'b0;
    @(posedge clk);

    // =================================================================
    // T5: All 4 queues request simultaneously — served round-robin
    //     Verify each gets exactly one slot over 4 consecutive cycles
    // =================================================================
    $display("\n--- T5: All 4 queues simultaneous, round-robin ---");
    clear_all();
    drive_read_req(0, 5'h01, 3'd0, 3'd3, 6'd2);
    drive_read_req(1, 5'h02, 3'd0, 3'd3, 6'd2);
    drive_read_req(2, 5'h03, 3'd1, 3'd3, 6'd2);
    drive_read_req(3, 5'h04, 3'd5, 3'd3, 6'd2);

    begin : rr_check
      integer i;
      reg [3:0] served;
      served = 4'b0;
      for (i = 0; i < 4; i = i + 1) begin
        @(posedge clk); #1;
        served = served | operand_issued_o;
      end
      check(served == 4'b1111, "All 4 queues served within 4 cycles");
    end
    operand_request_valid_i = 4'b0;
    @(posedge clk);

    // =================================================================
    // T6: ALU writeback — VRF write port driven correctly
    // =================================================================
    $display("\n--- T6: ALU writeback to VRF ---");
    clear_all();
    alu_result_req_i   = 1'b1;
    alu_result_addr_i  = 8'h10;
    alu_result_wdata_i = 64'hDEAD_BEEF_CAFE_BABE;
    alu_result_be_i    = 8'hFF;
    @(posedge clk); #1;

    check(vrf_req_o == 1'b1,                          "vrf_req_o asserted for write");
    check(vrf_wen_o == 1'b1,                          "vrf_wen_o=1 (WRITE)");
    check(vrf_addr_o == 8'h10,                        "vrf_addr_o = ALU addr");
    check(vrf_wdata_o == 64'hDEAD_BEEF_CAFE_BABE,     "vrf_wdata_o = ALU data");
    check(alu_result_gnt_o == 1'b1,                   "alu_result_gnt_o=1");
    check(mfpu_result_gnt_o == 1'b0,                  "mfpu_result_gnt_o=0 (not requesting)");
    clear_all();
    @(posedge clk);

    // =================================================================
    // T7: MFPU writeback
    // =================================================================
    $display("\n--- T7: MFPU writeback to VRF ---");
    clear_all();
    mfpu_result_req_i   = 1'b1;
    mfpu_result_addr_i  = 8'h20;
    mfpu_result_wdata_i = 64'h1234_5678_ABCD_EF01;
    mfpu_result_be_i    = 8'hFF;
    @(posedge clk); #1;

    check(vrf_wen_o == 1'b1,                       "vrf_wen_o=1 for MFPU write");
    check(vrf_addr_o == 8'h20,                     "vrf_addr_o = MFPU addr");
    check(vrf_wdata_o == 64'h1234_5678_ABCD_EF01,  "vrf_wdata_o = MFPU data");
    check(mfpu_result_gnt_o == 1'b1,               "mfpu_result_gnt_o=1");
    check(alu_result_gnt_o == 1'b0,                "alu_result_gnt_o=0 (not requesting)");
    clear_all();
    @(posedge clk);

    // =================================================================
    // T8: VFPU writeback
    // =================================================================
    $display("\n--- T8: VFPU writeback to VRF ---");
    clear_all();
    vfpu_result_req_i   = 1'b1;
    vfpu_result_addr_i  = 8'h30;
    vfpu_result_wdata_i = 64'hAAAA_BBBB_CCCC_DDDD;
    vfpu_result_be_i    = 8'hFF;
    @(posedge clk); #1;

    check(vrf_wen_o == 1'b1,                       "vrf_wen_o=1 for VFPU write");
    check(vrf_addr_o == 8'h30,                     "vrf_addr_o = VFPU addr");
    check(vfpu_result_gnt_o == 1'b1,               "vfpu_result_gnt_o=1");
    check(alu_result_gnt_o  == 1'b0,               "alu_result_gnt_o=0");
    check(mfpu_result_gnt_o == 1'b0,               "mfpu_result_gnt_o=0");
    clear_all();
    @(posedge clk);

    // =================================================================
    // T9: ALU + MFPU simultaneous — ALU must win (higher priority)
    //     MFPU should get NO grant this cycle
    // =================================================================
    $display("\n--- T9: Priority: ALU > MFPU simultaneous ---");
    clear_all();
    alu_result_req_i    = 1'b1;
    alu_result_addr_i   = 8'h40;
    alu_result_wdata_i  = 64'hAAAA_AAAA_AAAA_AAAA;
    alu_result_be_i     = 8'hFF;
    mfpu_result_req_i   = 1'b1;
    mfpu_result_addr_i  = 8'h50;
    mfpu_result_wdata_i = 64'hBBBB_BBBB_BBBB_BBBB;
    mfpu_result_be_i    = 8'hFF;
    @(posedge clk); #1;

    check(alu_result_gnt_o  == 1'b1, "ALU wins priority over MFPU");
    check(mfpu_result_gnt_o == 1'b0, "MFPU grant=0 (lost arbitration)");
    check(vrf_addr_o == 8'h40,       "VRF uses ALU address (not MFPU)");
    check(vrf_wdata_o == 64'hAAAA_AAAA_AAAA_AAAA, "VRF data = ALU data");

    // Next cycle: ALU done, MFPU should now get the bus
    alu_result_req_i = 1'b0;
    @(posedge clk); #1;
    check(mfpu_result_gnt_o == 1'b1, "MFPU wins next cycle once ALU releases");
    check(vrf_addr_o == 8'h50,       "VRF uses MFPU address in cycle 2");
    clear_all();
    @(posedge clk);

    // =================================================================
    // T10: Full priority chain — ALU > MFPU > VFPU > MASKU > SLDU > LDU
    //      All 6 FUs request simultaneously; verify grant order
    // =================================================================
    $display("\n--- T10: Full priority chain (all 6 FUs simultaneous) ---");
    clear_all();
    alu_result_req_i    = 1'b1; alu_result_addr_i   = 8'h01; alu_result_wdata_i  = 64'h1; alu_result_be_i   = 8'hFF;
    mfpu_result_req_i   = 1'b1; mfpu_result_addr_i  = 8'h02; mfpu_result_wdata_i = 64'h2; mfpu_result_be_i  = 8'hFF;
    vfpu_result_req_i   = 1'b1; vfpu_result_addr_i  = 8'h03; vfpu_result_wdata_i = 64'h3; vfpu_result_be_i  = 8'hFF;
    masku_result_req_i  = 1'b1; masku_result_addr_i = 8'h04; masku_result_wdata_i= 64'h4; masku_result_be_i = 8'hFF;
    sldu_result_req_i   = 1'b1; sldu_result_addr_i  = 8'h05; sldu_result_wdata_i = 64'h5; sldu_result_be_i  = 8'hFF;
    ldu_result_req_i    = 1'b1; ldu_result_addr_i   = 8'h06; ldu_result_wdata_i  = 64'h6; ldu_result_be_i   = 8'hFF;

    @(posedge clk); #1;
    check(alu_result_gnt_o  == 1'b1, "Cycle1: ALU granted (highest priority)");
    check(mfpu_result_gnt_o == 1'b0, "Cycle1: MFPU not granted");
    check(vfpu_result_gnt_o == 1'b0, "Cycle1: VFPU not granted");
    alu_result_req_i = 1'b0;

    @(posedge clk); #1;
    check(mfpu_result_gnt_o  == 1'b1, "Cycle2: MFPU granted");
    check(vfpu_result_gnt_o  == 1'b0, "Cycle2: VFPU not granted");
    mfpu_result_req_i = 1'b0;

    @(posedge clk); #1;
    check(vfpu_result_gnt_o  == 1'b1, "Cycle3: VFPU granted");
    vfpu_result_req_i = 1'b0;

    @(posedge clk); #1;
    check(masku_result_gnt_o == 1'b1, "Cycle4: MASKU granted");
    masku_result_req_i = 1'b0;

    @(posedge clk); #1;
    check(sldu_result_gnt_o  == 1'b1, "Cycle5: SLDU granted");
    sldu_result_req_i = 1'b0;

    @(posedge clk); #1;
    check(ldu_result_gnt_o   == 1'b1, "Cycle6: LDU granted (lowest priority)");
    ldu_result_req_i = 1'b0;
    @(posedge clk);

    // =================================================================
    // T11: LSU exception flush forwarded
    // =================================================================
    $display("\n--- T11: LSU exception flush forwarded ---");
    clear_all();
    lsu_ex_flush_i = 1'b1;
    @(posedge clk); #1;
    check(lsu_ex_flush_o == 1'b1, "lsu_ex_flush_o=1 when flush asserted");
    lsu_ex_flush_i = 1'b0;
    @(posedge clk); #1;
    check(lsu_ex_flush_o == 1'b0, "lsu_ex_flush_o=0 after flush deasserted");

    // =================================================================
    // Summary
    // =================================================================
    $display("\n=============================================================");
    $display("  RESULTS: %0d passed, %0d failed", pass_cnt, fail_cnt);
    if (fail_cnt == 0)
      $display("  Status: ALL TESTS PASSED");
    else
      $display("  Status: FAILURES DETECTED");
    $display("=============================================================");

    #20;
    $finish;
  end

endmodule
