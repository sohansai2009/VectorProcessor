// =============================================================================
// TESTBENCH: vpu_vfpu_tb.v
//
// Purpose: Pipelined verification of vpu_vfpu (three-phase design)
//
// Strategy: Back-to-back pipeline overlap tests — multiple instructions
//   issued into different slots without waiting for previous to commit.
//   Results matched back to instructions via vfpu_result_id_o.
//
// Note on expected values:
//   The vfpu uses simplified behavioral models (not IEEE-754 hardware).
//   Expected values are computed from those models:
//     VFADD:   a ^ b
//     VFSUB:   a ^ b ^ ~0
//     VFMUL:   {a[63], a[62:0] ^ b[62:0]}
//     VFDIV:   {a[63]^b[63], a[62:0]}
//     VFMADD:  (a ^ b) ^ c
//     VFNMADD: (a ^ b ^ ~0) ^ c
//     VFMSUB:  (a ^ b) ^ (c ^ ~0)
//     VFMIN:   a < b ? a : b
//     VFMAX:   a > b ? a : b
//     VFCMP:   a == b ? 1 : 0
//     VFCLASS: {63'b0, a[63]}
//
// Tests (11 checks total):
//   P1: VFADD  slot0 (0xAA^0x55=0xFF)           || VFSUB  slot1
//   P2: VFMUL  slot0 (XOR mantissa)             || VFDIV  slot1
//   P3: VFMADD slot0 (3-op, (a^b)^c=0xEDCB)    || VFNMADD slot1 (3-op)
//   P4: VFMIN  slot0 || VFMAX slot1 || VFCMP slot2   (3 back-to-back)
//   P5: VFMSUB slot0 (3-op)                     || VFCLASS slot1
//
// =============================================================================

`timescale 1ns / 1ps

module vpu_vfpu_tb;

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
  localparam OP_VFADD    = 8'h00;
  localparam OP_VFSUB    = 8'h01;
  localparam OP_VFMUL    = 8'h02;
  localparam OP_VFDIV    = 8'h03;
  localparam OP_VFSQRT   = 8'h04;
  localparam OP_VFMADD   = 8'h05;
  localparam OP_VFNMADD  = 8'h06;
  localparam OP_VFMSUB   = 8'h07;
  localparam OP_VFNMSUB  = 8'h08;
  localparam OP_VFCMP    = 8'h09;
  localparam OP_VFMIN    = 8'h0A;
  localparam OP_VFMAX    = 8'h0B;
  localparam OP_VFCVT    = 8'h0C;
  localparam OP_VFREDSUM = 8'h0D;
  localparam OP_VFREDMAX = 8'h0E;
  localparam OP_VFCLASS  = 8'h0F;

  // =========================================================================
  // DUT SIGNALS
  // =========================================================================
  reg              vfu_operation_valid_i;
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
  reg  [2:0]       vfu_fp_rm_i;
  reg              vfu_wide_fp_imm_i;
  reg  [1:0]       vfu_cvt_resize_i;
  reg  [LOG_VL-1:0] vfu_vl_i;
  reg  [LOG_VL-1:0] vfu_vstart_i;
  reg  [8:0]       vfu_vtype_i;

  reg  [3*ELEM_W-1:0] vfpu_operand_i;
  reg  [2:0]       vfpu_operand_valid_i;
  wire [2:0]       vfpu_operand_ready_o;

  wire             vfpu_result_req_o;
  wire [3:0]       vfpu_result_id_o;
  wire [ADDR_W-1:0] vfpu_result_addr_o;
  wire [ELEM_W-1:0] vfpu_result_wdata_o;
  wire [ELEM_W/8-1:0] vfpu_result_be_o;
  reg              vfpu_result_gnt_i;

  reg  [ELEM_W/8-1:0] mask_i;
  reg              mask_valid_i;
  wire             mask_ready_o;

  wire             vfpu_ready_o;
  wire [NrVInsn-1:0] vfpu_vinsn_done_o;
  wire [4:0]       fflags_ex_o;
  wire             fflags_ex_valid_o;

  wire             vfpu_red_complete_o;
  wire             vfpu_red_req_valid_o;
  reg              vfpu_red_valid_i;
  wire             vfpu_red_ready_o;
  reg              vfpu_red_gnt_i;
  reg  [ELEM_W-1:0] vfpu_red_operand_i;

  reg  [2:0]       lane_id_i;

  // =========================================================================
  // DUT INSTANTIATION
  // =========================================================================
  vpu_vfpu #(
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
    .vfu_fp_rm_i            (vfu_fp_rm_i),
    .vfu_wide_fp_imm_i      (vfu_wide_fp_imm_i),
    .vfu_cvt_resize_i       (vfu_cvt_resize_i),
    .vfu_vl_i               (vfu_vl_i),
    .vfu_vstart_i           (vfu_vstart_i),
    .vfu_vtype_i            (vfu_vtype_i),
    .vfpu_ready_o           (vfpu_ready_o),
    .vfpu_vinsn_done_o      (vfpu_vinsn_done_o),
    .vfpu_operand_i         (vfpu_operand_i),
    .vfpu_operand_valid_i   (vfpu_operand_valid_i),
    .vfpu_operand_ready_o   (vfpu_operand_ready_o),
    .vfpu_result_req_o      (vfpu_result_req_o),
    .vfpu_result_id_o       (vfpu_result_id_o),
    .vfpu_result_addr_o     (vfpu_result_addr_o),
    .vfpu_result_wdata_o    (vfpu_result_wdata_o),
    .vfpu_result_be_o       (vfpu_result_be_o),
    .vfpu_result_gnt_i      (vfpu_result_gnt_i),
    .mask_i                 (mask_i),
    .mask_valid_i           (mask_valid_i),
    .mask_ready_o           (mask_ready_o),
    .vfpu_red_complete_o    (vfpu_red_complete_o),
    .vfpu_red_req_valid_o   (vfpu_red_req_valid_o),
    .vfpu_red_valid_i       (vfpu_red_valid_i),
    .vfpu_red_ready_o       (vfpu_red_ready_o),
    .vfpu_red_gnt_i         (vfpu_red_gnt_i),
    .vfpu_red_operand_i     (vfpu_red_operand_i),
    .fflags_ex_o            (fflags_ex_o),
    .fflags_ex_valid_o      (fflags_ex_valid_o)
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
    $dumpfile("vpu_vfpu_tb.vcd");
    $dumpvars(0, vpu_vfpu_tb);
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
      vfpu_operand_valid_i  = 3'b000;
      vfpu_result_gnt_i     = 1'b0;
      mask_valid_i          = 1'b0;
      mask_i                = 8'hFF;
      vfpu_red_valid_i      = 1'b0;
      vfpu_red_gnt_i        = 1'b0;
      lane_id_i             = 3'b000;
      @(posedge clk);
      @(posedge clk);
      rst_n = 1'b1;
      @(posedge clk);
    end
  endtask

  // issue_instruction: issues one FP instruction and returns immediately.
  // op0 = operand0 (vs1 / src a)
  // op1 = operand1 (vs2 / src b)
  // op2 = operand2 (vd  / src c, FMA/FMSUB only)
  // use_fma: 1 for 3-operand instructions (VFMADD, VFNMADD, VFMSUB, VFNMSUB)
  task issue_instruction;
    input [3:0]        slot_id;
    input [7:0]        op_code;
    input [ELEM_W-1:0] op0;
    input [ELEM_W-1:0] op1;
    input [ELEM_W-1:0] op2;
    input              use_fma;  // 1 = 3-operand
    input [LOG_VL-1:0] vl;
    input [1:0]        sew;      // 2'b10=32-bit FP, 2'b11=64-bit FP
    begin
      while (vfpu_ready_o == 1'b0) @(posedge clk);

      vfpu_operand_i        = {op2, op1, op0};
      vfpu_operand_valid_i  = use_fma ? 3'b111 : 3'b011;
      mask_i                = 8'hFF;
      mask_valid_i          = 1'b1;

      vfu_operation_valid_i = 1'b1;
      vfu_op_id_i           = slot_id;
      vfu_op_i              = op_code;
      vfu_vm_i              = 1'b0;
      vfu_use_vs1_i         = 1'b1;
      vfu_use_vs2_i         = 1'b1;
      vfu_use_vd_op_i       = use_fma;
      vfu_scalar_op_i       = 64'h0;
      vfu_use_scalar_op_i   = 1'b0;
      vfu_vd_i              = {1'b0, slot_id};
      vfu_use_vd_i          = 1'b1;
      vfu_swap_vs2_vd_op_i  = 1'b0;
      vfu_fp_rm_i           = 3'b000;
      vfu_wide_fp_imm_i     = 1'b0;
      vfu_cvt_resize_i      = 2'b00;
      vfu_vl_i              = vl;
      vfu_vstart_i          = 6'h0;
      vfu_vtype_i           = {7'b000_0000, sew};

      @(posedge clk);

      vfu_operation_valid_i = 1'b0;
      vfpu_operand_valid_i  = 3'b000;
      mask_valid_i          = 1'b0;
    end
  endtask

  // collect_pipelined_results: collects n_results results in arrival order.
  // Reads result_id and wdata for each, then issues a grant.
  task collect_pipelined_results;
    input  integer          n_results;
    output reg [3:0]        col_ids   [0:2];
    output reg [ELEM_W-1:0] col_wdata [0:2];
    integer i;
    integer timeout;
    begin
      for (i = 0; i < n_results; i = i + 1) begin
        timeout = 0;
        while (vfpu_result_req_o == 1'b0 && timeout < 200) begin
          @(posedge clk);
          timeout = timeout + 1;
        end

        if (timeout >= 200) begin
          $display("  [ERROR] TIMEOUT waiting for result %0d", i);
          col_ids[i]   = 4'hF;
          col_wdata[i] = 64'hDEAD_DEAD_DEAD_DEAD;
          test_fail    = test_fail + 1;
        end else begin
          col_ids[i]   = vfpu_result_id_o;
          col_wdata[i] = vfpu_result_wdata_o;
          $display("  [RESULT %0d] slot=%0d  wdata=0x%016X  fflags=%05b",
                   i, vfpu_result_id_o, vfpu_result_wdata_o, fflags_ex_o);
          vfpu_result_gnt_i = 1'b1;
          @(posedge clk);
          vfpu_result_gnt_i = 1'b0;
          @(posedge clk);
        end
      end
    end
  endtask

  // check_pipelined_result: find slot_id in collected arrays, compare to expected.
  task check_pipelined_result;
    input [3:0]            slot_id;
    input [ELEM_W-1:0]     expected;
    input [80*8-1:0]       test_name;
    input integer          n_results;
    input reg [3:0]        col_ids   [0:2];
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
    $display("  VPU_VFPU PIPELINED VERIFICATION TESTBENCH");
    $display("=============================================================================");
    $display("");

    reset_dut();

    begin : pipeline_tests
      reg [3:0]        col_ids   [0:2];
      reg [ELEM_W-1:0] col_wdata [0:2];

      // -----------------------------------------------------------------------
      // P1: VFADD slot0 || VFSUB slot1
      //
      // VFADD: a=0x00AA, b=0x0055
      //   result = a ^ b = 0xAA ^ 0x55 = 0x00FF
      //
      // VFSUB: a=0x00FF, b=0x000F
      //   result = a ^ b ^ ~0 = 0xFF ^ 0x0F ^ 0xFFFF_FFFF_FFFF_FFFF
      //          = 0x00F0 ^ 0xFFFF_FFFF_FFFF_FFFF = 0xFFFF_FFFF_FFFF_FF0F
      // -----------------------------------------------------------------------
      $display("-----------------------------------------------------------");
      $display("[P1] VFADD slot0 (0xAA^0x55=0xFF) || VFSUB slot1");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VFADD,
                        64'h0000_0000_0000_00AA,
                        64'h0000_0000_0000_0055,
                        64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VFSUB,
                        64'h0000_0000_0000_00FF,
                        64'h0000_0000_0000_000F,
                        64'h0, 1'b0, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      // VFADD: 0xAA ^ 0x55 = 0xFF
      check_pipelined_result(4'h0, 64'h0000_0000_0000_00FF,
                             "P1: VFADD slot0 0xAA^0x55",    2, col_ids, col_wdata);
      // VFSUB: 0xFF ^ 0x0F ^ ~0 = 0xFFFF_FFFF_FFFF_FF0F
      check_pipelined_result(4'h1, 64'hFFFF_FFFF_FFFF_FF0F,
                             "P1: VFSUB slot1 0xFF^0x0F^~0", 2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P2: VFMUL slot0 || VFDIV slot1
      //
      // VFMUL: a=0x00F0, b=0x000F
      //   result = {a[63]=0, a[62:0] ^ b[62:0]}
      //          = {0, 0x00F0 ^ 0x000F} = 0x00FF
      //
      // VFDIV: a=0x0F0F, b=0x00FF  (both positive: sign = 0^0 = 0)
      //   result = {a[63]^b[63], a[62:0]} = {0, 0x0F0F} = 0x0F0F
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P2] VFMUL slot0 (XOR mantissa) || VFDIV slot1");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VFMUL,
                        64'h0000_0000_0000_00F0,
                        64'h0000_0000_0000_000F,
                        64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VFDIV,
                        64'h0000_0000_0000_0F0F,
                        64'h0000_0000_0000_00FF,
                        64'h0, 1'b0, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      // VFMUL: {0, 0x00F0^0x000F} = 0x00FF
      check_pipelined_result(4'h0, 64'h0000_0000_0000_00FF,
                             "P2: VFMUL slot0 XOR mantissa", 2, col_ids, col_wdata);
      // VFDIV: {0, 0x0F0F} = 0x0F0F
      check_pipelined_result(4'h1, 64'h0000_0000_0000_0F0F,
                             "P2: VFDIV slot1 passthru a",   2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P3: VFMADD slot0 (3-op) || VFNMADD slot1 (3-op)
      //
      // VFMADD: a=0xAAAA, b=0x5555, c=0x1234
      //   result = (a ^ b) ^ c = 0xFFFF ^ 0x1234 = 0xEDCB
      //
      // VFNMADD: a=0xF0F0, b=0x0F0F, c=0x5A5A
      //   result = (a ^ b ^ ~0) ^ c
      //          = (0xFFFF ^ 0xFFFF_FFFF_FFFF_FFFF) ^ 0x5A5A
      //          = 0xFFFF_FFFF_FFFF_0000 ^ 0x5A5A
      //          = 0xFFFF_FFFF_FFFF_5A5A
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P3] VFMADD slot0 (3-op) || VFNMADD slot1 (3-op)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VFMADD,
                        64'h0000_0000_0000_AAAA,
                        64'h0000_0000_0000_5555,
                        64'h0000_0000_0000_1234,
                        1'b1, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VFNMADD,
                        64'h0000_0000_0000_F0F0,
                        64'h0000_0000_0000_0F0F,
                        64'h0000_0000_0000_5A5A,
                        1'b1, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      // VFMADD: (0xAAAA^0x5555)^0x1234 = 0xFFFF^0x1234 = 0xEDCB
      check_pipelined_result(4'h0, 64'h0000_0000_0000_EDCB,
                             "P3: VFMADD  slot0 (a^b)^c",        2, col_ids, col_wdata);
      // VFNMADD: (0xFFFF^~0)^0x5A5A = 0xFFFF_FFFF_FFFF_0000^0x5A5A = 0xFFFF_FFFF_FFFF_5A5A
      check_pipelined_result(4'h1, 64'hFFFF_FFFF_FFFF_5A5A,
                             "P3: VFNMADD slot1 (a^b^~0)^c",     2, col_ids, col_wdata);

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P4: Three back-to-back: VFMIN slot0 || VFMAX slot1 || VFCMP slot2
      //
      // VFMIN: a=0x0064 (100), b=0x00C8 (200) → min(a,b) = 0x0064
      // VFMAX: a=0x00FF (255), b=0x000F  (15) → max(a,b) = 0x00FF
      // VFCMP: a = b = 0xDEAD_BEEF_DEAD_BEEF  → equal → result = 1
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P4] VFMIN slot0 || VFMAX slot1 || VFCMP slot2  (3 slots)");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VFMIN,
                        64'h0000_0000_0000_0064,
                        64'h0000_0000_0000_00C8,
                        64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VFMAX,
                        64'h0000_0000_0000_00FF,
                        64'h0000_0000_0000_000F,
                        64'h0, 1'b0, 6'h1, 2'b11);
      issue_instruction(4'h2, OP_VFCMP,
                        64'hDEAD_BEEF_DEAD_BEEF,
                        64'hDEAD_BEEF_DEAD_BEEF,
                        64'h0, 1'b0, 6'h1, 2'b11);

      // Collect first two results
      collect_pipelined_results(2, col_ids, col_wdata);
      // VFMIN: min(100, 200) = 100 = 0x64
      check_pipelined_result(4'h0, 64'h0000_0000_0000_0064,
                             "P4: VFMIN slot0 min(100,200)", 2, col_ids, col_wdata);
      // VFMAX: max(255, 15) = 255 = 0xFF
      check_pipelined_result(4'h1, 64'h0000_0000_0000_00FF,
                             "P4: VFMAX slot1 max(255,15)",  2, col_ids, col_wdata);

      // Collect third result
      begin : p4_third
        reg [3:0]        c1_ids   [0:2];
        reg [ELEM_W-1:0] c1_wdata [0:2];
        collect_pipelined_results(1, c1_ids, c1_wdata);
        // VFCMP: 0xDEAD... == 0xDEAD... → 1
        check_pipelined_result(4'h2, 64'h0000_0000_0000_0001,
                               "P4: VFCMP slot2 equal->1", 1, c1_ids, c1_wdata);
      end

      @(posedge clk); @(posedge clk);

      // -----------------------------------------------------------------------
      // P5: VFMSUB slot0 (3-op) || VFCLASS slot1
      //
      // VFMSUB: a=0x1234, b=0x5678, c=0xAAAA
      //   result = (a ^ b) ^ (c ^ ~0)
      //          = 0x444C ^ 0xFFFF_FFFF_FFFF_5555
      //          = 0xFFFF_FFFF_FFFF_1119
      //
      // VFCLASS: a=0x8000_0000_0000_0001  (sign bit = 1 → negative)
      //   result = {63'b0, a[63]} = 1
      // -----------------------------------------------------------------------
      $display("");
      $display("-----------------------------------------------------------");
      $display("[P5] VFMSUB slot0 (3-op) || VFCLASS slot1");
      $display("-----------------------------------------------------------");

      issue_instruction(4'h0, OP_VFMSUB,
                        64'h0000_0000_0000_1234,
                        64'h0000_0000_0000_5678,
                        64'h0000_0000_0000_AAAA,
                        1'b1, 6'h1, 2'b11);
      issue_instruction(4'h1, OP_VFCLASS,
                        64'h8000_0000_0000_0001,
                        64'h0,
                        64'h0, 1'b0, 6'h1, 2'b11);

      collect_pipelined_results(2, col_ids, col_wdata);
      // VFMSUB: (0x1234^0x5678) ^ (0xAAAA^~0) = 0x444C ^ 0xFFFF_FFFF_FFFF_5555
      //        = 0xFFFF_FFFF_FFFF_1119
      check_pipelined_result(4'h0, 64'hFFFF_FFFF_FFFF_1119,
                             "P5: VFMSUB slot0 (a^b)^(c^~0)", 2, col_ids, col_wdata);
      // VFCLASS: a[63]=1 → result = 1
      check_pipelined_result(4'h1, 64'h0000_0000_0000_0001,
                             "P5: VFCLASS slot1 sign=1->1",   2, col_ids, col_wdata);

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
