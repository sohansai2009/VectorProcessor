// =============================================================================
// TESTBENCH: vpu_vmul_tb.v
//
// Purpose: Pipelined verification of vpu_vmul (three-phase design)
//
// Strategy: Skip sequential sanity checks (already validated on vpu_valu).
//   Go directly to back-to-back pipeline overlap tests: multiple instructions
//   issued into different slots without waiting for previous to commit.
//   Results matched back to instructions via vmul_result_id_o.
//
// Tests:
//   P1: VMUL  slot0 (5*3=15)       || VMUL  slot1 (7*6=42)
//   P2: VMACC slot0 (10+(4*5)=30)  || VNMSAC slot1 (20-(3*4)=8)
//   P3: VMADD slot0 (2+(3*4)=14)   || VNMSUB slot1 (10-(2*3)=4)
//   P4: VMUL slot0 || VMULH slot1 || VSMUL slot2  (3 back-to-back)
//
// =============================================================================

`timescale 1ns / 1ps

module vpu_vmul_tb;

  // =========================================================================
  // PARAMETERS
  // =========================================================================
  parameter NrLanes = 8;
  parameter NrVInsn = 16;
  parameter ELEM_W  = 64;
  parameter LOG_VL  = 6;
  parameter REG_W   = 5;
  parameter ADDR_W  = 12;

  // =========================================================================
  // CLOCK & RESET
  // =========================================================================
  reg clk;
  reg rst_n;

  // =========================================================================
  // OPCODES
  // =========================================================================
  localparam OP_VMUL   = 8'h00;
  localparam OP_VMULH  = 8'h01;
  localparam OP_VMACC  = 8'h02;
  localparam OP_VNMSAC = 8'h03;
  localparam OP_VMADD  = 8'h04;
  localparam OP_VNMSUB = 8'h05;
  localparam OP_VSMUL  = 8'h06;

  // =========================================================================
  // DUT SIGNALS
  // =========================================================================
  reg  vfu_operation_valid_i;
  reg  [3:0]       vfu_op_id_i;
  reg  [7:0]       vfu_op_i;
  reg              vfu_vm_i;
  reg              vfu_use_vs1_i;
  reg              vfu_use_vs2_i;
  reg              vfu_use_vd_op_i;
  reg  [ELEM_W-1:0] vfu_scalar_op_i;
  reg              vfu_use_scalar_op_i;
  reg  [REG_W-1:0] vfu_vd_i;
  reg              vfu_use_vd_i;
  reg              vfu_swap_vs2_vd_op_i;
  reg  [1:0]       vfu_cvt_resize_i;
  reg  [LOG_VL-1:0] vfu_vl_i;
  reg  [LOG_VL-1:0] vfu_vstart_i;
  reg  [8:0]       vfu_vtype_i;

  reg  [3*ELEM_W-1:0] vmul_operand_i;
  reg  [2:0]       vmul_operand_valid_i;
  wire [2:0]       vmul_operand_ready_o;

  wire             vmul_result_req_o;
  wire [3:0]       vmul_result_id_o;
  wire [ADDR_W-1:0] vmul_result_addr_o;
  wire [ELEM_W-1:0] vmul_result_wdata_o;
  wire [ELEM_W/8-1:0] vmul_result_be_o;
  reg              vmul_result_gnt_i;

  reg  [ELEM_W/8-1:0] mask_i;
  reg              mask_valid_i;
  wire             mask_ready_o;

  wire             vmul_ready_o;
  wire [NrVInsn-1:0] vmul_vinsn_done_o;

  reg  [2:0]       lane_id_i;

  // =========================================================================
  // DUT INSTANTIATION
  // =========================================================================
  vpu_vmul #(
    .NrLanes (NrLanes),
    .NrVInsn (NrVInsn),
    .ELEM_W  (ELEM_W),
    .LOG_VL  (LOG_VL),
    .REG_W   (REG_W),
    .ADDR_W  (ADDR_W)
  ) dut (
    .clk_i                  (clk),
    .rst_ni                 (rst_n),
    .lane_id_i              (lane_id_i),
    .vfu_operation_valid_i  (vfu_operation_valid_i),
    .vfu_op_id_i            (vfu_op_id_i),
    .vfu_op_i               (vfu_op_i),
    .vfu_vm_i               (vfu_vm_i),
    .vfu_use_vs1_i          (vfu_use_vs1_i),
    .vfu_use_vs2_i          (vfu_use_vs2_i),
    .vfu_use_vd_op_i        (vfu_use_vd_op_i),
    .vfu_scalar_op_i        (vfu_scalar_op_i),
    .vfu_use_scalar_op_i    (vfu_use_scalar_op_i),
    .vfu_vd_i               (vfu_vd_i),
    .vfu_use_vd_i           (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i   (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i       (vfu_cvt_resize_i),
    .vfu_vl_i               (vfu_vl_i),
    .vfu_vstart_i           (vfu_vstart_i),
    .vfu_vtype_i            (vfu_vtype_i),
    .vmul_ready_o           (vmul_ready_o),
    .vmul_vinsn_done_o      (vmul_vinsn_done_o),
    .vmul_operand_i         (vmul_operand_i),
    .vmul_operand_valid_i   (vmul_operand_valid_i),
    .vmul_operand_ready_o   (vmul_operand_ready_o),
    .vmul_result_req_o      (vmul_result_req_o),
    .vmul_result_id_o       (vmul_result_id_o),
    .vmul_result_addr_o     (vmul_result_addr_o),
    .vmul_result_wdata_o    (vmul_result_wdata_o),
    .vmul_result_be_o       (vmul_result_be_o),
    .vmul_result_gnt_i      (vmul_result_gnt_i),
    .mask_i                 (mask_i),
    .mask_valid_i           (mask_valid_i),
    .mask_ready_o           (mask_ready_o)
  );

  // =========================================================================
  // CLOCK GENERATION
  // =========================================================================
  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  // =========================================================================
  // VCD DUMP
  // =========================================================================
  initial begin
    $dumpfile("vpu_vmul_tb.vcd");
    $dumpvars(0, vpu_vmul_tb);
  end

  // =========================================================================
  // TEST COUNTERS
  // =========================================================================
  integer test_pass;
  integer test_fail;

  // =========================================================================
  // TASKS
  // =========================================================================

  task reset_dut;
    begin
      rst_n                 = 1'b0;
      vfu_operation_valid_i = 1'b0;
      vmul_operand_valid_i  = 3'b000;
      vmul_result_gnt_i     = 1'b0;
      mask_valid_i          = 1'b0;
      mask_i                = 8'hFF;
      lane_id_i             = 3'b000;
      @(posedge clk);
      @(posedge clk);
      rst_n = 1'b1;
      @(posedge clk);
    end
  endtask

  // issue_instruction: issues one instruction and returns immediately.
  // op0 = operand0 (vs1/vs2), op1 = operand1 (vs2/vd), op2 = accumulator (vd, 3-op only)
  // use_acc: 1 for 3-operand instructions (VMACC, VNMSAC, VMADD, VNMSUB)
  task issue_instruction;
    input [3:0]        slot_id;
    input [7:0]        op_code;
    input [ELEM_W-1:0] op0;
    input [ELEM_W-1:0] op1;
    input [ELEM_W-1:0] op2;      // accumulator; ignored for 2-op instructions
    input              use_acc;  // 1 = 3-operand
    input [LOG_VL-1:0] vl;
    input [1:0]        sew;
    begin
      while (vmul_ready_o == 1'b0) @(posedge clk);

      vmul_operand_i        = {op2, op1, op0};
      vmul_operand_valid_i  = use_acc ? 3'b111 : 3'b011;
      mask_i                = 8'hFF;
      mask_valid_i          = 1'b1;

      vfu_operation_valid_i = 1'b1;
      vfu_op_id_i           = slot_id;
      vfu_op_i              = op_code;
      vfu_vm_i              = 1'b0;
      vfu_use_vs1_i         = 1'b1;
      vfu_use_vs2_i         = 1'b1;
      vfu_use_vd_op_i       = use_acc;
      vfu_scalar_op_i       = 64'h0;
      vfu_use_scalar_op_i   = 1'b0;
      vfu_vd_i              = {1'b0, slot_id};
      vfu_use_vd_i          = 1'b1;
      vfu_swap_vs2_vd_op_i  = 1'b0;
      vfu_cvt_resize_i      = 2'b00;
      vfu_vl_i              = vl;
      vfu_vstart_i          = 6'h0;
      vfu_vtype_i           = {7'b000_0000, sew};

      @(posedge clk);

      vfu_operation_valid_i = 1'b0;
      vmul_operand_valid_i  = 3'b000;
      mask_valid_i          = 1'b0;
    end
  endtask

  // collect_pipelined_results: collects n_results results in arrival order.
  // Reads result_id and wdata for each, then grants.
  task collect_pipelined_results;
    input  integer        n_results;
    output reg [3:0]      col_ids   [0:2];
    output reg [ELEM_W-1:0] col_wdata [0:2];
    integer i;
    integer timeout;
    begin
      for (i = 0; i < n_results; i = i + 1) begin
        timeout = 0;
        while (vmul_result_req_o == 1'b0 && timeout < 200) begin
          @(posedge clk);
          timeout = timeout + 1;
        end

        if (timeout >= 200) begin
          $display("  [ERROR] TIMEOUT waiting for result %0d", i);
          col_ids[i]   = 4'hF;
          col_wdata[i] = 64'hDEAD_DEAD_DEAD_DEAD;
          test_fail    = test_fail + 1;
        end else begin
          col_ids[i]   = vmul_result_id_o;
          col_wdata[i] = vmul_result_wdata_o;
          $display("  [RESULT %0d] slot=%0d  wdata=0x%016X",
                   i, vmul_result_id_o, vmul_result_wdata_o);
          vmul_result_gnt_i = 1'b1;
          @(posedge clk);
          vmul_result_gnt_i = 1'b0;
          @(posedge clk);
        end
      end
    end
  endtask

  // check_pipelined_result: find slot_id in collected arrays, compare to expected.
  task check_pipelined_result;
    input [3:0]          slot_id;
    input [ELEM_W-1:0]   expected;
    input [80*8-1:0]     test_name;
    input integer        n_results;
    input reg [3:0]      col_ids   [0:2];
    input reg [ELEM_W-1:0] col_wdata [0:2];
    integer i;
    reg found;
    begin
      found = 0;
      for (i = 0; i < n_results; i = i + 1) begin
        if (col_ids[i] == slot_id) begin
          found = 1;
          if (col_wdata[i] == expected) begin
            $display("[PASS] %s: slot %0d got 0x%016X (expected 0x%016X)",
                     test_name, slot_id, col_wdata[i], expected);
            test_pass = test_pass + 1;
          end else begin
            $display("[FAIL] %s: slot %0d got 0x%016X (expected 0x%016X)",
                     test_name, slot_id, col_wdata[i], expected);
            test_fail = test_fail + 1;
          end
        end
      end
      if (!found) begin
        $display("[FAIL] %s: slot %0d result never received", test_name, slot_id);
        test_fail = test_fail + 1;
      end
    end
  endtask

  // =========================================================================
  // MAIN TEST SEQUENCE
  // =========================================================================
  initial begin
    test_pass = 0;
    test_fail = 0;

    $display("");
    $display("=============================================================================");
    $display("  VPU_VMUL PIPELINED VERIFICATION TESTBENCH");
    $display("=============================================================================");
    $display("");

    reset_dut();

    begin : pipeline_tests
      reg [3:0]        col_ids   [0:2];
      reg [ELEM_W-1:0] col_wdata [0:2];

      // -----------------------------------------------------------------------
      // P1: VMUL slot0 (5*3=15) || VMUL slot1 (7*6=42)
      // Two basic multiplies issued back-to-back into different slots.
      // -----------------------------------------------------------------------
      $display("-----------------------------------------------------------");
      $display("[P1] VMUL slot0 (5*3=15) || VMUL slot1 (7*6=42)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VMUL,
                        64'h5, 64'h3, 64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VMUL,
                        64'h7, 64'h6, 64'h0, 1'b0, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'hF,  "P1: VMUL slot0 5*3",  2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h2A, "P1: VMUL slot1 7*6",  2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P2: VMACC slot0 (10+(4*5)=30) || VNMSAC slot1 (20-(3*4)=8)
      // 3-operand MAC instructions: accumulator captured in operand2.
      // VMACC: vd + (vs1 * vs2) = 10 + (4*5) = 30
      // VNMSAC: vd - (vs1 * vs2) = 20 - (3*4) = 8
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P2] VMACC slot0 (10+(4*5)=30) || VNMSAC slot1 (20-(3*4)=8)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VMACC,
                        64'h4, 64'h5, 64'hA, 1'b1, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VNMSAC,
                        64'h3, 64'h4, 64'h14, 1'b1, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'h1E, "P2: VMACC  slot0 10+(4*5)", 2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h8,  "P2: VNMSAC slot1 20-(3*4)", 2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P3: VMADD slot0 (2+(3*4)=14) || VNMSUB slot1 (10-(2*3)=4)
      // VMADD:  vs1 + (vs2 * vd) = 2 + (3*4) = 14
      // VNMSUB: vs1 - (vs2 * vd) = 10 - (2*3) = 4
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P3] VMADD slot0 (2+(3*4)=14) || VNMSUB slot1 (10-(2*3)=4)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VMADD,
                        64'h2, 64'h3, 64'h4, 1'b1, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VNMSUB,
                        64'hA, 64'h2, 64'h3, 1'b1, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'hE, "P3: VMADD  slot0 2+(3*4)",  2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h4, "P3: VNMSUB slot1 10-(2*3)", 2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P4: Three back-to-back: VMUL slot0 || VMULH slot1 || VSMUL slot2
      // VMUL:  8*9 = 72
      // VMULH: (100*200) >> 64 = 0  (result fits in low half, high half = 0)
      // VSMUL: 6*7 = 42 (simplified fixed-point, same as VMUL in this design)
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P4] VMUL slot0 || VMULH slot1 || VSMUL slot2  (3 slots)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VMUL,
                        64'h8,  64'h9,   64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VMULH,
                        64'h64, 64'hC8,  64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h2, OP_VSMUL,
                        64'h6,  64'h7,   64'h0, 1'b0, 6'h1, 2'b11);

      // Collect first two results
      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'h48, "P4: VMUL  slot0 8*9",          2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h0,  "P4: VMULH slot1 high(100*200)", 2, col_ids, col_wdata);

      // Collect the third result
      begin : p4_third
        reg [3:0]        c1_ids   [0:2];
        reg [ELEM_W-1:0] c1_wdata [0:2];
        collect_pipelined_results(1, c1_ids, c1_wdata);
        check_pipelined_result(4'h2, 64'h2A, "P4: VSMUL slot2 6*7", 1, c1_ids, c1_wdata);
      end

      @(posedge clk); @(posedge clk);
    end

    // =========================================================================
    // TEST SUMMARY
    // =========================================================================
    $display("");
    $display("=============================================================================");
    $display("  TEST SUMMARY");
    $display("=============================================================================");
    $display("  Passed: %0d", test_pass);
    $display("  Failed: %0d", test_fail);
    $display("  Total:  %0d", test_pass + test_fail);
    $display("");
    if (test_fail == 0)
      $display("  ALL TESTS PASSED");
    else
      $display("  SOME TESTS FAILED - Review output above");
    $display("=============================================================================");
    $display("");

    $finish;
  end

  // Global timeout
  initial begin
    #500000;
    $display("ERROR: SIMULATION TIMEOUT");
    $finish;
  end

endmodule
