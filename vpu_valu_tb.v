// =============================================================================
// TESTBENCH: vpu_valu_tb.v
//
// Purpose: Two-phase verification of vpu_valu (three-phase pipelined design)
//
// Phase 1 — Sequential:
//   One instruction at a time through slot 0. Each instruction fully commits
//   before the next is issued. Covers: VADD, VSUB, VAND, VOR, VXOR,
//   VSLL, VSRL, VSRA, VMIN, VMAX.
//
// Phase 2 — Pipeline overlap:
//   Two instructions issued back-to-back into different slots without waiting
//   for the first to commit. Verifies that while Instr A is in the commit
//   phase, Instr B enters the issue phase simultaneously. Results are matched
//   back to their instructions using valu_result_id_o.
//
// =============================================================================

`timescale 1ns / 1ps

module vpu_valu_tb;

  // =========================================================================
  // TESTBENCH PARAMETERS
  // =========================================================================
  parameter NrLanes = 8;
  parameter NrVInsn = 16;
  parameter ELEM_W = 64;
  parameter LOG_VL = 6;
  parameter REG_W = 5;
  parameter ADDR_W = 12;

  // =========================================================================
  // CLOCK & RESET
  // =========================================================================
  reg clk;
  reg rst_n;

  // =========================================================================
  // OPERATION OPCODES
  // =========================================================================
  localparam OP_VADD     = 8'h00;
  localparam OP_VSUB     = 8'h01;
  localparam OP_VAND     = 8'h02;
  localparam OP_VOR      = 8'h03;
  localparam OP_VXOR     = 8'h04;
  localparam OP_VSLL     = 8'h05;
  localparam OP_VSRL     = 8'h06;
  localparam OP_VSRA     = 8'h07;
  localparam OP_VMIN     = 8'h08;
  localparam OP_VMAX     = 8'h09;
  localparam OP_VSLIDEUP = 8'h0A;
  localparam OP_VSLIDEDN = 8'h0B;
  localparam OP_VREDSUM  = 8'h0C;
  localparam OP_VREDMAX  = 8'h0D;
  localparam OP_VREDMIN  = 8'h0E;

  // =========================================================================
  // DUT SIGNALS
  // =========================================================================
  reg vfu_operation_valid_i;
  reg [3:0] vfu_op_id_i;
  reg [7:0] vfu_op_i;
  reg vfu_vm_i;
  reg vfu_use_vs1_i;
  reg vfu_use_vs2_i;
  reg vfu_use_vd_op_i;
  reg [ELEM_W-1:0] vfu_scalar_op_i;
  reg vfu_use_scalar_op_i;
  reg [REG_W-1:0] vfu_vd_i;
  reg vfu_use_vd_i;
  reg vfu_swap_vs2_vd_op_i;
  reg [1:0] vfu_cvt_resize_i;
  reg [LOG_VL-1:0] vfu_vl_i;
  reg [LOG_VL-1:0] vfu_vstart_i;
  reg [8:0] vfu_vtype_i;
  reg [3:0] alu_vxrm_i;

  reg [2*ELEM_W-1:0] valu_operand_i;
  reg [1:0] valu_operand_valid_i;
  wire [1:0] valu_operand_ready_o;

  wire valu_result_req_o;
  wire [3:0] valu_result_id_o;
  wire [ADDR_W-1:0] valu_result_addr_o;
  wire [ELEM_W-1:0] valu_result_wdata_o;
  wire [ELEM_W/8-1:0] valu_result_be_o;
  reg valu_result_gnt_i;

  reg [ELEM_W/8-1:0] mask_i;
  reg mask_valid_i;
  wire mask_ready_o;

  wire valu_ready_o;
  wire [NrVInsn-1:0] valu_vinsn_done_o;
  wire vxsat_flag_o;

  reg valu_red_valid_i;
  reg valu_red_gnt_i;
  reg [ELEM_W-1:0] valu_red_operand_i;
  wire valu_red_complete_o;
  wire valu_red_req_valid_o;
  wire valu_red_ready_o;

  reg [2:0] lane_id_i;

  // =========================================================================
  // INSTANTIATE DUT
  // =========================================================================
  vpu_valu #(
    .NrLanes   (NrLanes),
    .NrVInsn   (NrVInsn),
    .ELEM_W    (ELEM_W),
    .LOG_VL    (LOG_VL),
    .REG_W     (REG_W),
    .ADDR_W    (ADDR_W)
  ) dut (
    .clk_i                    (clk),
    .rst_ni                   (rst_n),
    .lane_id_i                (lane_id_i),
    .vxsat_flag_o             (vxsat_flag_o),
    .alu_vxrm_i               (alu_vxrm_i),
    .vfu_operation_valid_i    (vfu_operation_valid_i),
    .vfu_op_id_i              (vfu_op_id_i),
    .vfu_op_i                 (vfu_op_i),
    .vfu_vm_i                 (vfu_vm_i),
    .vfu_use_vs1_i            (vfu_use_vs1_i),
    .vfu_use_vs2_i            (vfu_use_vs2_i),
    .vfu_use_vd_op_i          (vfu_use_vd_op_i),
    .vfu_scalar_op_i          (vfu_scalar_op_i),
    .vfu_use_scalar_op_i      (vfu_use_scalar_op_i),
    .vfu_vd_i                 (vfu_vd_i),
    .vfu_use_vd_i             (vfu_use_vd_i),
    .vfu_swap_vs2_vd_op_i     (vfu_swap_vs2_vd_op_i),
    .vfu_cvt_resize_i         (vfu_cvt_resize_i),
    .vfu_vl_i                 (vfu_vl_i),
    .vfu_vstart_i             (vfu_vstart_i),
    .vfu_vtype_i              (vfu_vtype_i),
    .valu_ready_o             (valu_ready_o),
    .valu_vinsn_done_o        (valu_vinsn_done_o),
    .valu_operand_i           (valu_operand_i),
    .valu_operand_valid_i     (valu_operand_valid_i),
    .valu_operand_ready_o     (valu_operand_ready_o),
    .valu_result_req_o        (valu_result_req_o),
    .valu_result_id_o         (valu_result_id_o),
    .valu_result_addr_o       (valu_result_addr_o),
    .valu_result_wdata_o      (valu_result_wdata_o),
    .valu_result_be_o         (valu_result_be_o),
    .valu_result_gnt_i        (valu_result_gnt_i),
    .valu_red_complete_o      (valu_red_complete_o),
    .valu_red_req_valid_o     (valu_red_req_valid_o),
    .valu_red_valid_i         (valu_red_valid_i),
    .valu_red_ready_o         (valu_red_ready_o),
    .valu_red_gnt_i           (valu_red_gnt_i),
    .valu_red_operand_i       (valu_red_operand_i),
    .mask_i                   (mask_i),
    .mask_valid_i             (mask_valid_i),
    .mask_ready_o             (mask_ready_o)
  );

  // =========================================================================
  // CLOCK GENERATION
  // =========================================================================
  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;
  end

  // =========================================================================
  // VCD FILE GENERATION FOR WAVEFORM ANALYSIS
  // =========================================================================
  initial begin
    $dumpfile("vpu_valu_tb.vcd");
    $dumpvars(0, vpu_valu_tb);
  end

  // =========================================================================
  // TEST CONTROL VARIABLES
  // =========================================================================
  integer test_pass;
  integer test_fail;

  // =========================================================================
  // HELPER TASKS
  // =========================================================================

  task reset_dut;
    begin
      rst_n = 1'b0;
      vfu_operation_valid_i = 1'b0;
      valu_operand_valid_i = 2'b00;
      valu_result_gnt_i = 1'b0;
      mask_valid_i = 1'b0;
      mask_i = 8'b1111_1111;
      valu_red_valid_i = 1'b0;
      valu_red_gnt_i = 1'b0;
      lane_id_i = 3'b000;
      
      @(posedge clk);
      @(posedge clk);
      rst_n = 1'b1;
      @(posedge clk);
    end
  endtask

  // Returns timed_out=1 if result never arrived; does NOT touch test_pass/test_fail.
  task wait_for_result;
    output reg timed_out;
    integer timeout;
    integer max_timeout;
    begin
      timed_out = 0;
      timeout = 0;
      max_timeout = 100;

      while (valu_result_req_o == 1'b0 && timeout < max_timeout) begin
        @(posedge clk);
        timeout = timeout + 1;
        $display("  Cycle %0d: Waiting for result... valu_result_req_o=%b, valu_ready_o=%b",
                 timeout, valu_result_req_o, valu_ready_o);
      end

      if (timeout >= max_timeout) begin
        $display("  [ERROR] TIMEOUT: Result never came! Waited %0d cycles", timeout);
        $display("    valu_result_req_o = %b", valu_result_req_o);
        $display("    valu_ready_o = %b", valu_ready_o);
        $display("    valu_vinsn_done_o = %016b", valu_vinsn_done_o);
        timed_out = 1;
      end else begin
        $display("  [SUCCESS] Result arrived after %0d cycles", timeout);
        $display("  DUT Output (valu_result_wdata_o): 0x%016X", valu_result_wdata_o);
      end
    end
  endtask

  task grant_writeback;
    begin
      valu_result_gnt_i = 1'b1;
      @(posedge clk);
      valu_result_gnt_i = 1'b0;
    end
  endtask

  task check_result;
    input [ELEM_W-1:0] expected;
    input [80*8-1:0] test_name;
    begin
      if (valu_result_wdata_o == expected) begin
        $display("[PASS] %s: Got 0x%016X (expected 0x%016X)", 
                 test_name, valu_result_wdata_o, expected);
        test_pass = test_pass + 1;
      end else begin
        $display("[FAIL] %s: Got 0x%016X (expected 0x%016X)", 
                 test_name, valu_result_wdata_o, expected);
        test_fail = test_fail + 1;
      end
    end
  endtask

  task run_operation;
    input [7:0] op_code;
    input [80*8-1:0] op_name;
    input [ELEM_W-1:0] operand1;
    input [ELEM_W-1:0] operand2;
    input [ELEM_W-1:0] expected_result;
    input [LOG_VL-1:0] vl;
    input [1:0] sew;  // 00=8b, 01=16b, 10=32b, 11=64b

    integer test_index;
    reg [ELEM_W-1:0] op1_packed;
    reg [ELEM_W-1:0] op2_packed;
    reg timed_out;

    begin
      test_index = test_pass + test_fail;

      $display("");
      $display("-----------------------------------------------------------");
      $display("[TEST %0d] %s", test_index + 1, op_name);
      $display("-----------------------------------------------------------");
      $display("  Operation:   0x%02X (%s)", op_code, op_name);
      $display("  Operand 1:   0x%016X", operand1);
      $display("  Operand 2:   0x%016X", operand2);
      $display("  Expected:    0x%016X", expected_result);
      $display("  Vector Len:  %0d elements", vl);
      $display("");

      // --- Wait for slot 0 to be free before issuing ---
      // valu_ready_o = ~vinsn_valid[vfu_op_id_i], so with op_id=0 we must
      // wait until slot 0 is cleared by the previous instruction's writeback.
      $display("[READY] Waiting for DUT slot 0 to be available...");
      while (valu_ready_o == 1'b0) @(posedge clk);
      $display("[READY] Slot available, issuing instruction.");

      op1_packed = operand1;
      op2_packed = operand2;

      $display("[SETUP] Configuring DUT...");
      valu_operand_i = {op2_packed, op1_packed};
      valu_operand_valid_i = 2'b11;
      mask_i = 8'b1111_1111;
      mask_valid_i = 1'b1;

      vfu_operation_valid_i = 1'b1;
      vfu_op_id_i = 4'h0;   // always slot 0 for sequential execution
      vfu_op_i = op_code;
      vfu_vm_i = 1'b0;
      vfu_use_vs1_i = 1'b1;
      vfu_use_vs2_i = 1'b1;
      vfu_use_vd_op_i = 1'b0;
      vfu_scalar_op_i = 64'h0;
      vfu_use_scalar_op_i = 1'b0;
      vfu_vd_i = 5'b00000;
      vfu_use_vd_i = 1'b1;
      vfu_swap_vs2_vd_op_i = 1'b0;
      vfu_cvt_resize_i = 2'b00;
      vfu_vl_i = vl;
      vfu_vstart_i = 6'b000000;
      vfu_vtype_i = {7'b000_0000, sew};
      alu_vxrm_i = 4'b0000;

      @(posedge clk);

      vfu_operation_valid_i = 1'b0;
      valu_operand_valid_i = 2'b00;
      mask_valid_i = 1'b0;

      $display("[EXECUTE] Waiting for result...");
      wait_for_result(timed_out);

      if (timed_out) begin
        $display("[ABORT] This test timed out, skipping check.");
        test_fail = test_fail + 1;
        @(posedge clk);
        return;
      end

      $display("[RESULT] DUT Output: 0x%016X", valu_result_wdata_o);

      // Check result BEFORE granting — in the pipelined design the result queue
      // read pointer advances on the grant cycle, so wdata changes after grant.
      $display("[VERIFY] Checking result...");
      check_result(expected_result, op_name);

      $display("[GRANT] Sending writeback grant...");
      grant_writeback();

      @(posedge clk);
    end
  endtask

  // =========================================================================
  // PIPELINE OVERLAP HELPERS
  // =========================================================================

  // issue_instruction: fires one instruction into the DUT and returns immediately.
  // Does NOT wait for the result. The caller is responsible for collecting
  // results separately via collect_pipelined_results.
  //
  // slot_id  : which queue slot to use (must be different per in-flight instr)
  // op_code  : ALU operation
  // operand0 : source A
  // operand1 : source B
  // vl       : vector length
  // sew      : element width (2'b11 = 64-bit)
  task issue_instruction;
    input [3:0]          slot_id;
    input [7:0]          op_code;
    input [ELEM_W-1:0]   operand0;
    input [ELEM_W-1:0]   operand1;
    input [LOG_VL-1:0]   vl;
    input [1:0]          sew;
    begin
      // Wait for the queue to have room
      while (valu_ready_o == 1'b0) @(posedge clk);

      valu_operand_i        = {operand1, operand0};
      valu_operand_valid_i  = 2'b11;
      mask_i                = 8'b1111_1111;
      mask_valid_i          = 1'b1;

      vfu_operation_valid_i = 1'b1;
      vfu_op_id_i           = slot_id;
      vfu_op_i              = op_code;
      vfu_vm_i              = 1'b0;
      vfu_use_vs1_i         = 1'b1;
      vfu_use_vs2_i         = 1'b1;
      vfu_use_vd_op_i       = 1'b0;
      vfu_scalar_op_i       = 64'h0;
      vfu_use_scalar_op_i   = 1'b0;
      vfu_vd_i              = {1'b0, slot_id};  // unique vd per slot for address tracing
      vfu_use_vd_i          = 1'b1;
      vfu_swap_vs2_vd_op_i  = 1'b0;
      vfu_cvt_resize_i      = 2'b00;
      vfu_vl_i              = vl;
      vfu_vstart_i          = 6'b000000;
      vfu_vtype_i           = {7'b000_0000, sew};
      alu_vxrm_i            = 4'b0000;

      @(posedge clk);

      // Deassert after one cycle
      vfu_operation_valid_i = 1'b0;
      valu_operand_valid_i  = 2'b00;
      mask_valid_i          = 1'b0;
    end
  endtask

  // collect_pipelined_results: collects exactly n_results results from the DUT.
  // For each result, it:
  //   1. Waits for valu_result_req_o
  //   2. Reads result_id and wdata
  //   3. Grants the writeback
  // The caller matches results to instructions by comparing result_id to slot_id.
  //
  // Results are returned in two flat arrays indexed [0..n_results-1]:
  //   collected_ids[i]    : valu_result_id_o at the time of collection
  //   collected_wdata[i]  : valu_result_wdata_o at the time of collection
  task collect_pipelined_results;
    input  integer        n_results;
    output reg [3:0]      collected_ids   [0:1];  // max 2 for our tests
    output reg [ELEM_W-1:0] collected_wdata [0:1];
    integer i;
    integer timeout;
    begin
      for (i = 0; i < n_results; i = i + 1) begin
        timeout = 0;
        while (valu_result_req_o == 1'b0 && timeout < 200) begin
          @(posedge clk);
          timeout = timeout + 1;
        end

        if (timeout >= 200) begin
          $display("  [ERROR] TIMEOUT waiting for result %0d", i);
          collected_ids[i]   = 4'hF;
          collected_wdata[i] = 64'hDEAD_DEAD_DEAD_DEAD;
          test_fail = test_fail + 1;
        end else begin
          collected_ids[i]   = valu_result_id_o;
          collected_wdata[i] = valu_result_wdata_o;
          $display("  [RESULT %0d] slot_id=%0d  wdata=0x%016X",
                   i, valu_result_id_o, valu_result_wdata_o);
          // Grant this result
          valu_result_gnt_i = 1'b1;
          @(posedge clk);
          valu_result_gnt_i = 1'b0;
          @(posedge clk);
        end
      end
    end
  endtask

  // check_pipelined_result: find the result with the matching slot_id from the
  // collected arrays and compare it to expected.
  task check_pipelined_result;
    input [3:0]          slot_id;
    input [ELEM_W-1:0]   expected;
    input [80*8-1:0]     test_name;
    input integer        n_results;
    input reg [3:0]      collected_ids   [0:1];
    input reg [ELEM_W-1:0] collected_wdata [0:1];
    integer i;
    reg found;
    begin
      found = 0;
      for (i = 0; i < n_results; i = i + 1) begin
        if (collected_ids[i] == slot_id) begin
          found = 1;
          if (collected_wdata[i] == expected) begin
            $display("[PASS] %s: slot %0d got 0x%016X (expected 0x%016X)",
                     test_name, slot_id, collected_wdata[i], expected);
            test_pass = test_pass + 1;
          end else begin
            $display("[FAIL] %s: slot %0d got 0x%016X (expected 0x%016X)",
                     test_name, slot_id, collected_wdata[i], expected);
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
  // MAIN TEST SEQUENCE - MULTIPLE TEST CASES
  // =========================================================================
  initial begin
    test_pass = 0;
    test_fail = 0;

    $display("");
    $display("=============================================================================");
    $display("  VPU_VALU COMPREHENSIVE TESTBENCH");
    $display("=============================================================================");
    $display("");

    reset_dut();

    // =====================================================================
    // ARITHMETIC OPERATIONS (64-bit)
    // =====================================================================
    $display("ARITHMETIC OPERATIONS (64-bit, SEW=11):");
    $display("=============================================================================");
    
    run_operation(OP_VADD, "VADD: 5 + 3", 
                  64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003, 
                  64'h0000_0000_0000_0008, 6'h1, 2'b11);
    
    run_operation(OP_VADD, "VADD: 100 + 50", 
                  64'h0000_0000_0000_0064, 64'h0000_0000_0000_0032, 
                  64'h0000_0000_0000_0096, 6'h1, 2'b11);
    
    run_operation(OP_VSUB, "VSUB: 10 - 3", 
                  64'h0000_0000_0000_000A, 64'h0000_0000_0000_0003, 
                  64'h0000_0000_0000_0007, 6'h1, 2'b11);
    
    run_operation(OP_VSUB, "VSUB: 20 - 5", 
                  64'h0000_0000_0000_0014, 64'h0000_0000_0000_0005, 
                  64'h0000_0000_0000_000F, 6'h1, 2'b11);

    // =====================================================================
    // LOGICAL OPERATIONS (64-bit)
    // =====================================================================
    $display("");
    $display("LOGICAL OPERATIONS (64-bit, SEW=11):");
    $display("=============================================================================");
    
    run_operation(OP_VAND, "VAND: 0xF0 & 0x0F", 
                  64'h00000000000000F0, 64'h000000000000000F, 
                  64'h0000000000000000, 6'h1, 2'b11);
    
    run_operation(OP_VAND, "VAND: 0xFF & 0x0F", 
                  64'h00000000000000FF, 64'h000000000000000F, 
                  64'h000000000000000F, 6'h1, 2'b11);
    
    run_operation(OP_VOR, "VOR: 0xF0 | 0x0F", 
                  64'h00000000000000F0, 64'h000000000000000F, 
                  64'h00000000000000FF, 6'h1, 2'b11);
    
    run_operation(OP_VXOR, "VXOR: 0xFF ^ 0x0F", 
                  64'h00000000000000FF, 64'h000000000000000F, 
                  64'h00000000000000F0, 6'h1, 2'b11);

    // =====================================================================
    // SHIFT OPERATIONS (64-bit)
    // =====================================================================
    $display("");
    $display("SHIFT OPERATIONS (64-bit, SEW=11):");
    $display("=============================================================================");
    
    run_operation(OP_VSLL, "VSLL: 1 << 2", 
                  64'h0000_0000_0000_0001, 64'h0000_0000_0000_0002, 
                  64'h0000_0000_0000_0004, 6'h1, 2'b11);
    
    run_operation(OP_VSRL, "VSRL: 8 >> 2",
                  64'h0000_0000_0000_0008, 64'h0000_0000_0000_0002,
                  64'h0000_0000_0000_0002, 6'h1, 2'b11);

    // Signed right shift: -8 (0xFFF...F8) >> 2 = -2 (0xFFF...FE), sign-extended
    run_operation(OP_VSRA, "VSRA: -8 >>> 2",
                  64'hFFFF_FFFF_FFFF_FFF8, 64'h0000_0000_0000_0002,
                  64'hFFFF_FFFF_FFFF_FFFE, 6'h1, 2'b11);

    // =====================================================================
    // MIN/MAX OPERATIONS (64-bit)
    // =====================================================================
    $display("");
    $display("MIN/MAX OPERATIONS (64-bit, SEW=11):");
    $display("=============================================================================");
    
    run_operation(OP_VMIN, "VMIN: min(10, 5)", 
                  64'h0000_0000_0000_000A, 64'h0000_0000_0000_0005, 
                  64'h0000_0000_0000_0005, 6'h1, 2'b11);
    
    run_operation(OP_VMIN, "VMIN: min(5, 10)", 
                  64'h0000_0000_0000_0005, 64'h0000_0000_0000_000A, 
                  64'h0000_0000_0000_0005, 6'h1, 2'b11);
    
    run_operation(OP_VMAX, "VMAX: max(10, 5)", 
                  64'h0000_0000_0000_000A, 64'h0000_0000_0000_0005, 
                  64'h0000_0000_0000_000A, 6'h1, 2'b11);
    
    run_operation(OP_VMAX, "VMAX: max(5, 10)", 
                  64'h0000_0000_0000_0005, 64'h0000_0000_0000_000A, 
                  64'h0000_0000_0000_000A, 6'h1, 2'b11);

    // =====================================================================
    // PIPELINE OVERLAP TESTS
    //
    // Each test below:
    //   1. Issues Instr A (slot 0) — does NOT wait for it to commit
    //   2. Immediately issues Instr B (slot 1) once the queue has room
    //      (valu_ready_o goes high again after A enters the issue phase)
    //   3. Collects both results, matching each to its slot via result_id_o
    //
    // This exercises the Accept→Issue→Commit overlap:
    //   While A is in commit, B is in issue simultaneously.
    // =====================================================================
    $display("");
    $display("PIPELINE OVERLAP TESTS (back-to-back, different slots):");
    $display("=============================================================================");

    begin : pipeline_tests
      reg [3:0]        col_ids   [0:1];
      reg [ELEM_W-1:0] col_wdata [0:1];

      // -------------------------------------------------------------------
      // Test P1: VADD slot0 (5+3=8) overlapped with VSUB slot1 (20-7=13)
      // -------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[PIPELINE TEST P1] VADD slot0 || VSUB slot1");
      $display("-----------------------------------------------------------");
      $display("  Slot 0: VADD  5 + 3  = 8");
      $display("  Slot 1: VSUB  20 - 7 = 13");

      issue_instruction(4'h0, OP_VADD,
                        64'h0000_0000_0000_0005, 64'h0000_0000_0000_0003,
                        6'h1, 2'b11);
      // Issue B immediately — no wait between them
      issue_instruction(4'h1, OP_VSUB,
                        64'h0000_0000_0000_0014, 64'h0000_0000_0000_0007,
                        6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'h0000_0000_0000_0008,
                             "P1: VADD slot0 5+3",   2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h0000_0000_0000_000D,
                             "P1: VSUB slot1 20-7",  2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -------------------------------------------------------------------
      // Test P2: VOR slot0 (0xF0|0x0F=0xFF) overlapped with VAND slot1 (0xFF&0x0F=0x0F)
      // -------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[PIPELINE TEST P2] VOR slot0 || VAND slot1");
      $display("-----------------------------------------------------------");
      $display("  Slot 0: VOR   0xF0 | 0x0F = 0xFF");
      $display("  Slot 1: VAND  0xFF & 0x0F = 0x0F");

      issue_instruction(4'h0, OP_VOR,
                        64'h00000000000000F0, 64'h000000000000000F,
                        6'h1, 2'b11);
      issue_instruction(4'h1, OP_VAND,
                        64'h00000000000000FF, 64'h000000000000000F,
                        6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'h00000000000000FF,
                             "P2: VOR  slot0 F0|0F", 2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'h000000000000000F,
                             "P2: VAND slot1 FF&0F", 2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -------------------------------------------------------------------
      // Test P3: VSLL slot0 (1<<3=8) overlapped with VSRA slot1 (-16>>>2=-4)
      // -------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[PIPELINE TEST P3] VSLL slot0 || VSRA slot1");
      $display("-----------------------------------------------------------");
      $display("  Slot 0: VSLL  1 << 3        = 8");
      $display("  Slot 1: VSRA  -16 >>> 2     = -4");

      issue_instruction(4'h0, OP_VSLL,
                        64'h0000_0000_0000_0001, 64'h0000_0000_0000_0003,
                        6'h1, 2'b11);
      issue_instruction(4'h1, OP_VSRA,
                        64'hFFFF_FFFF_FFFF_FFF0, 64'h0000_0000_0000_0002,
                        6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      check_pipelined_result(4'h0, 64'h0000_0000_0000_0008,
                             "P3: VSLL slot0 1<<3",       2, col_ids, col_wdata);
      check_pipelined_result(4'h1, 64'hFFFF_FFFF_FFFF_FFFC,
                             "P3: VSRA slot1 -16>>>2",    2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -------------------------------------------------------------------
      // Test P4: Three back-to-back instructions (slots 0, 1, 2)
      //          VADD + VXOR + VMAX
      // -------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[PIPELINE TEST P4] VADD slot0 || VXOR slot1 || VMAX slot2");
      $display("-----------------------------------------------------------");
      $display("  Slot 0: VADD  100 + 200     = 300");
      $display("  Slot 1: VXOR  0xFF ^ 0xAA   = 0x55");
      $display("  Slot 2: VMAX  max(7, 15)    = 15");

      begin : p4
        reg [3:0]        col3_ids   [0:1];
        reg [ELEM_W-1:0] col3_wdata [0:1];

        issue_instruction(4'h0, OP_VADD,
                          64'h0000_0000_0000_0064, 64'h0000_0000_0000_00C8,
                          6'h1, 2'b11);
        issue_instruction(4'h1, OP_VXOR,
                          64'h00000000000000FF, 64'h00000000000000AA,
                          6'h1, 2'b11);
        issue_instruction(4'h2, OP_VMAX,
                          64'h0000_0000_0000_0007, 64'h0000_0000_0000_000F,
                          6'h1, 2'b11);

        // Collect all 3 results
        // collect_pipelined_results only supports 2 at a time; collect in two rounds
        collect_pipelined_results(2, col3_ids, col3_wdata);
        check_pipelined_result(4'h0, 64'h0000_0000_0000_012C,
                               "P4: VADD slot0 100+200",  2, col3_ids, col3_wdata);
        check_pipelined_result(4'h1, 64'h0000_0000_0000_0055,
                               "P4: VXOR slot1 FF^AA",    2, col3_ids, col3_wdata);

        // Collect the third result
        begin : p4_third
          reg [3:0]        col1_ids   [0:1];
          reg [ELEM_W-1:0] col1_wdata [0:1];
          collect_pipelined_results(1, col1_ids, col1_wdata);
          check_pipelined_result(4'h2, 64'h0000_0000_0000_000F,
                                 "P4: VMAX slot2 max(7,15)", 1, col1_ids, col1_wdata);
        end
      end

      @(posedge clk); @(posedge clk);
    end

    // =====================================================================
    // TEST SUMMARY
    // =====================================================================
    @(posedge clk);
    @(posedge clk);

    $display("");
    $display("=============================================================================");
    $display("  TEST SUMMARY");
    $display("=============================================================================");
    $display("  Passed Tests: %0d", test_pass);
    $display("  Failed Tests: %0d", test_fail);
    $display("  Total Tests:  %0d", test_pass + test_fail);
    $display("");
    
    if (test_fail == 0) begin
      $display("  ✓ ALL TESTS PASSED");
    end else begin
      $display("  ✗ SOME TESTS FAILED - Review output above");
    end
    
    $display("=============================================================================");
    $display("");

    $finish;
  end
  
  // Global timeout (increased to ensure enough time)
  initial begin
    #500000;
    $display("");
    $display("=============================================================================");
    $display("  ERROR: SIMULATION TIMEOUT - Test did not complete");
    $display("=============================================================================");
    $finish;
  end

endmodule
