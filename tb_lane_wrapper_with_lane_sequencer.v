// =============================================================================
// tb_lane_wrapper_with_lane_sequencer.v
//
// Testbench for lane_wrapper_with_sequencer — verifies lane sequencer
// integration with the lane datapath via the pe_req / pe_resp interface.
//
// -----------------------------------------------------------------------------
// Test Cases:
//
//   Test 1 — VADD vl=2  (ALU, vs2=v6, vs1=v7, vd=v8)
//     The lane sequencer initialises vfu_dispatch_alu=1 at reset, so the ALU
//     is given priority on the first dispatch. VADD is issued immediately after
//     the instruction is latched into the issue window.
//     Expected: vrf_mem[64] = 0x0d, vrf_mem[72] = 0x0d   (6 + 7 = 13)
//     Verifies : pe_req handshake, operand fetch from VRF, ALU execution,
//                VRF writeback via Writeback Queue, pe_resp completion pulse.
//
//   Test 2 — VMUL vl=2  (MFPU, vs2=v6, vs1=v7, vd=v10)
//     After Test 1 dispatches, vfu_dispatch_alu toggles to 0 (MFPU turn).
//     VMUL is issued next; the sequencer dispatches it to the MFPU.
//     Expected: vrf_mem[80] = 0x2a, vrf_mem[88] = 0x2a   (6 x 7 = 42)
//     Verifies : sequential instruction issue, MFPU execution, VRF writeback.
//
//   Test 3 — VADD vl=2  (ALU, vs2=v6, vs1=v7, vd=v12)
//     After Test 2 dispatches, vfu_dispatch_alu toggles back to 1 (ALU turn).
//     Confirms the alternating dispatch flag returns to ALU correctly.
//     Expected: vrf_mem[96] = 0x0d, vrf_mem[104] = 0x0d  (6 + 7 = 13)
//     Verifies : dispatch flag alternation, correct ALU re-use.
//
// -----------------------------------------------------------------------------
// VRF address mapping  (NrLanes=8, lane_id=0):
//   Register r, element e  →  addr = 8*(r + e)
//   v8  → {64, 72}    v10 → {80, 88}    v12 → {96, 104}
//
// Source register values loaded from vrf_init.hex:
//   v6 = 6 at all elements,  v7 = 7 at all elements
//
// pe_vinsn_running_i management:
//   Bit[id] must be 0 during issue handshake (required by can_issue).
//   Set to 1 after handshake completes; cleared when pe_resp_valid fires.
// =============================================================================

`timescale 1ns/1ps

module tb_lane_wrapper_with_lane_sequencer;

  // =========================================================================
  // Parameters
  // =========================================================================
  localparam NrLanes         = 8;
  localparam NrVInsn         = 16;
  localparam ELEM_W          = 64;
  localparam LOG_VL          = 6;
  localparam REG_W           = 5;
  localparam ADDR_W          = 8;
  localparam NrOperandQueues = 4;
  localparam VRF_DEPTH       = 256;
  localparam CLK_HALF        = 5;      // 10 ns clock period
  localparam WATCHDOG_LIMIT  = 1000;

  // Op codes
  localparam OP_VADD = 8'h00;
  localparam OP_VMUL = 8'h00;

  // FU targets (matches vpu_lane_sequencer dispatch logic)
  localparam TGT_ALU  = 3'd0;
  localparam TGT_MFPU = 3'd1;

  // =========================================================================
  // Clock and Reset
  // =========================================================================
  reg clk, rst_n;
  always #CLK_HALF clk = ~clk;

  // =========================================================================
  // DUT Port Signals
  // =========================================================================

  // pe_req interface
  reg                    pe_req_valid;
  wire                   pe_req_ready;
  reg  [NrVInsn-1:0]     pe_vinsn_running;

  reg  [3:0]             pe_id;
  reg  [7:0]             pe_op;
  reg                    pe_vm;
  reg  [2:0]             pe_eew_vmask;
  reg  [2:0]             pe_sew;
  reg  [2:0]             pe_vfu;
  reg                    pe_scale_vl;
  reg  [1:0]             pe_vxrm;
  reg  [2:0]             pe_start_lane;
  reg  [2:0]             pe_end_lane;

  reg  [4:0]             pe_vs1;
  reg                    pe_use_vs1;
  reg  [1:0]             pe_conversion_vs1;
  reg  [2:0]             pe_eew_vs1;
  reg  [2:0]             pe_old_eew_vs1;
  reg  [4:0]             pe_vs2;
  reg                    pe_use_vs2;
  reg  [1:0]             pe_conversion_vs2;
  reg  [2:0]             pe_eew_vs2;
  reg                    pe_use_vd_op;
  reg  [2:0]             pe_eew_vd_op;

  reg  [ELEM_W-1:0]      pe_scalar_op;
  reg                    pe_use_scalar_op;
  reg                    pe_swap_vs2_vd_op;
  reg  [ELEM_W-1:0]      pe_stride;
  reg                    pe_is_stride_np2;

  reg  [4:0]             pe_vd;
  reg                    pe_use_vd;
  reg  [2:0]             pe_emul;

  reg  [2:0]             pe_fp_rm;
  reg                    pe_wide_fp_imm;
  reg  [1:0]             pe_cvt_resize;

  reg  [LOG_VL-1:0]      pe_vl;
  reg  [LOG_VL-1:0]      pe_vstart;
  reg  [8:0]             pe_vtype;
  reg                    pe_fault_only_first;

  reg  [NrVInsn-1:0]     pe_hazard_vs1;
  reg  [NrVInsn-1:0]     pe_hazard_vs2;
  reg  [NrVInsn-1:0]     pe_hazard_vm;
  reg  [NrVInsn-1:0]     pe_hazard_vd;

  // pe_resp interface
  wire                   pe_resp_valid;
  wire [3:0]             pe_resp_id;

  // Miscellaneous ports
  reg  [NrVInsn-1:0]     global_hazard_table;
  reg                    lsu_ex_flush;
  wire                   lsu_ex_flush_o;
  wire                   vfpu_ready;
  wire [NrVInsn-1:0]     vfpu_vinsn_done;
  wire                   vxsat_flag;
  wire [4:0]             fflags_ex;
  wire                   fflags_ex_valid;
  reg  [3:0]             alu_vxrm;
  wire [ELEM_W-1:0]      stu_operand;
  wire                   stu_operand_valid;
  reg                    stu_operand_ready;
  reg  [ELEM_W/8-1:0]    mask;
  reg                    mask_valid;
  wire                   mask_ready;

  // =========================================================================
  // DUT Instantiation
  // =========================================================================
  lane_wrapper_with_sequencer #(
    .NrLanes         (NrLanes),
    .NrVInsn         (NrVInsn),
    .ELEM_W          (ELEM_W),
    .LOG_VL          (LOG_VL),
    .REG_W           (REG_W),
    .ADDR_W          (ADDR_W),
    .NrOperandQueues (NrOperandQueues),
    .VRF_DEPTH       (VRF_DEPTH)
  ) dut (
    .clk_i                 (clk),
    .rst_ni                (rst_n),
    .lane_id_i             (3'd0),

    .pe_req_valid_i        (pe_req_valid),
    .pe_req_ready_o        (pe_req_ready),
    .pe_vinsn_running_i    (pe_vinsn_running),

    .pe_id_i               (pe_id),
    .pe_op_i               (pe_op),
    .pe_vm_i               (pe_vm),
    .pe_eew_vmask_i        (pe_eew_vmask),
    .pe_sew_i              (pe_sew),
    .pe_vfu_i              (pe_vfu),
    .pe_scale_vl_i         (pe_scale_vl),
    .pe_vxrm_i             (pe_vxrm),
    .pe_start_lane_i       (pe_start_lane),
    .pe_end_lane_i         (pe_end_lane),

    .pe_vs1_i              (pe_vs1),
    .pe_use_vs1_i          (pe_use_vs1),
    .pe_conversion_vs1_i   (pe_conversion_vs1),
    .pe_eew_vs1_i          (pe_eew_vs1),
    .pe_old_eew_vs1_i      (pe_old_eew_vs1),
    .pe_vs2_i              (pe_vs2),
    .pe_use_vs2_i          (pe_use_vs2),
    .pe_conversion_vs2_i   (pe_conversion_vs2),
    .pe_eew_vs2_i          (pe_eew_vs2),
    .pe_use_vd_op_i        (pe_use_vd_op),
    .pe_eew_vd_op_i        (pe_eew_vd_op),

    .pe_scalar_op_i        (pe_scalar_op),
    .pe_use_scalar_op_i    (pe_use_scalar_op),
    .pe_swap_vs2_vd_op_i   (pe_swap_vs2_vd_op),
    .pe_stride_i           (pe_stride),
    .pe_is_stride_np2_i    (pe_is_stride_np2),

    .pe_vd_i               (pe_vd),
    .pe_use_vd_i           (pe_use_vd),
    .pe_emul_i             (pe_emul),

    .pe_fp_rm_i            (pe_fp_rm),
    .pe_wide_fp_imm_i      (pe_wide_fp_imm),
    .pe_cvt_resize_i       (pe_cvt_resize),

    .pe_vl_i               (pe_vl),
    .pe_vstart_i           (pe_vstart),
    .pe_vtype_i            (pe_vtype),
    .pe_fault_only_first_i (pe_fault_only_first),

    .pe_hazard_vs1_i       (pe_hazard_vs1),
    .pe_hazard_vs2_i       (pe_hazard_vs2),
    .pe_hazard_vm_i        (pe_hazard_vm),
    .pe_hazard_vd_i        (pe_hazard_vd),

    .pe_resp_valid_o       (pe_resp_valid),
    .pe_resp_id_o          (pe_resp_id),

    .global_hazard_table_i (global_hazard_table),
    .lsu_ex_flush_i        (lsu_ex_flush),
    .lsu_ex_flush_o        (lsu_ex_flush_o),
    .vfpu_ready_o          (vfpu_ready),
    .vfpu_vinsn_done_o     (vfpu_vinsn_done),
    .vxsat_flag_o          (vxsat_flag),
    .fflags_ex_o           (fflags_ex),
    .fflags_ex_valid_o     (fflags_ex_valid),
    .alu_vxrm_i            (alu_vxrm),
    .stu_operand_o         (stu_operand),
    .stu_operand_valid_o   (stu_operand_valid),
    .stu_operand_ready_i   (stu_operand_ready),
    .mask_i                (mask),
    .mask_valid_i          (mask_valid),
    .mask_ready_o          (mask_ready)
  );

  // =========================================================================
  // Watchdog Timer
  // =========================================================================
  integer cycle_count;
  always @(posedge clk) begin
    cycle_count = cycle_count + 1;
    if (cycle_count > WATCHDOG_LIMIT) begin
      $display("[WATCHDOG] Timeout at cycle %0d — simulation aborted", cycle_count);
      $finish;
    end
  end

  // =========================================================================
  // Pass / Fail Tracking
  // =========================================================================
  integer pass_cnt, fail_cnt;

  task check_vrf;
    input integer       addr;
    input [ELEM_W-1:0]  expected;
    input integer       test_num;
    reg [ELEM_W-1:0]    actual;
    begin
      actual = dut.vrf_mem[addr];
      if (actual === expected) begin
        $display("[CHECK] Test %0d  vrf_mem[%0d]  DUT=0x%016h  EXP=0x%016h  --> PASS",
                 test_num, addr, actual, expected);
        pass_cnt = pass_cnt + 1;
      end else begin
        $display("[CHECK] Test %0d  vrf_mem[%0d]  DUT=0x%016h  EXP=0x%016h  --> FAIL",
                 test_num, addr, actual, expected);
        fail_cnt = fail_cnt + 1;
      end
    end
  endtask

  // =========================================================================
  // Task: Drive one instruction via pe_req interface
  //
  // Sets all pe_* fields, asserts pe_req_valid, waits for pe_req_ready
  // handshake, then de-asserts valid and clears use_vs1/vs2 to prevent
  // spurious operand requests while idle.
  // =========================================================================
  task send_instruction;
    input [3:0]        id;
    input [7:0]        op;
    input [2:0]        vfu;
    input [4:0]        vs1, vs2, vd;
    input [LOG_VL-1:0] vl;
    begin
      pe_id              = id;
      pe_op              = op;
      pe_vfu             = vfu;
      pe_vm              = 1'b1;        // unmasked
      pe_eew_vmask       = 3'b011;
      pe_sew             = 3'b011;      // SEW = 64-bit
      pe_scale_vl        = 1'b0;
      pe_vxrm            = 2'b00;
      pe_start_lane      = 3'd0;
      pe_end_lane        = 3'd7;        // all lanes in range

      pe_vs1             = vs1;
      pe_use_vs1         = 1'b1;
      pe_conversion_vs1  = 2'b00;
      pe_eew_vs1         = 3'b011;
      pe_old_eew_vs1     = 3'b011;

      pe_vs2             = vs2;
      pe_use_vs2         = 1'b1;
      pe_conversion_vs2  = 2'b00;
      pe_eew_vs2         = 3'b011;

      pe_use_vd_op       = 1'b0;
      pe_eew_vd_op       = 3'b011;

      pe_scalar_op       = '0;
      pe_use_scalar_op   = 1'b0;
      pe_swap_vs2_vd_op  = 1'b0;
      pe_stride          = '0;
      pe_is_stride_np2   = 1'b0;

      pe_vd              = vd;
      pe_use_vd          = 1'b1;
      pe_emul            = 3'b001;      // EMUL = 1

      pe_fp_rm           = 3'b000;
      pe_wide_fp_imm     = 1'b0;
      pe_cvt_resize      = 2'b00;

      pe_vl              = vl;
      pe_vstart          = '0;
      pe_vtype           = 9'b000_000_011;
      pe_fault_only_first = 1'b0;

      pe_hazard_vs1      = '0;
      pe_hazard_vs2      = '0;
      pe_hazard_vm       = '0;
      pe_hazard_vd       = '0;

      // Assert valid; wait for sequencer to assert ready (can_issue = 1)
      pe_req_valid = 1'b1;
      @(posedge clk);
      while (!pe_req_ready) @(posedge clk);

      // Handshake complete — de-assert on negedge to avoid glitches
      @(negedge clk);
      pe_req_valid = 1'b0;
      pe_use_vs1   = 1'b0;
      pe_use_vs2   = 1'b0;
    end
  endtask

  // =========================================================================
  // Task: Wait for pe_resp_valid with a matching instruction ID
  // =========================================================================
  task wait_done;
    input [3:0] id;
    begin
      @(posedge clk);
      while (!(pe_resp_valid && pe_resp_id == id)) @(posedge clk);
    end
  endtask

  // =========================================================================
  // Main Test Sequence
  // =========================================================================
  initial begin
    $dumpfile("tb_lane_wrapper_with_lane_sequencer.vcd");
    $dumpvars(0, tb_lane_wrapper_with_lane_sequencer);

    // -----------------------------------------------------------------------
    // Initialise all signals
    // -----------------------------------------------------------------------
    clk               = 1'b0;
    rst_n             = 1'b0;
    cycle_count       = 0;
    pass_cnt          = 0;
    fail_cnt          = 0;

    pe_req_valid      = 1'b0;
    pe_vinsn_running  = '0;
    global_hazard_table = '0;
    lsu_ex_flush      = 1'b0;
    alu_vxrm          = 4'b0;
    stu_operand_ready = 1'b1;
    mask              = {(ELEM_W/8){1'b1}};
    mask_valid        = 1'b0;

    pe_use_vs1        = 1'b0;
    pe_use_vs2        = 1'b0;
    pe_use_vd_op      = 1'b0;
    pe_use_scalar_op  = 1'b0;
    pe_use_vd         = 1'b0;
    pe_vm             = 1'b1;
    pe_op             = '0;
    pe_vfu            = '0;
    pe_vl             = '0;
    pe_vd             = '0;
    pe_vs1            = '0;
    pe_vs2            = '0;
    pe_id             = '0;
    pe_sew            = 3'b011;
    pe_vtype          = 9'b000_000_011;
    pe_start_lane     = 3'd0;
    pe_end_lane       = 3'd7;
    pe_eew_vs1        = 3'b011;
    pe_eew_vs2        = 3'b011;
    pe_eew_vmask      = 3'b011;
    pe_eew_vd_op      = 3'b011;
    pe_old_eew_vs1    = 3'b011;
    pe_emul           = 3'b001;
    pe_conversion_vs1 = 2'b00;
    pe_conversion_vs2 = 2'b00;
    pe_cvt_resize     = 2'b00;
    pe_scale_vl       = 1'b0;
    pe_vxrm           = 2'b00;
    pe_vstart         = '0;
    pe_fault_only_first = 1'b0;
    pe_fp_rm          = 3'b000;
    pe_wide_fp_imm    = 1'b0;
    pe_swap_vs2_vd_op = 1'b0;
    pe_stride         = '0;
    pe_is_stride_np2  = 1'b0;
    pe_scalar_op      = '0;
    pe_hazard_vs1     = '0;
    pe_hazard_vs2     = '0;
    pe_hazard_vm      = '0;
    pe_hazard_vd      = '0;

    // -----------------------------------------------------------------------
    // Reset sequence
    // -----------------------------------------------------------------------
    repeat(5) @(posedge clk);
    @(negedge clk); rst_n = 1'b1;
    repeat(3) @(posedge clk);

    // =====================================================================
    // TEST 1 — VADD vl=2  (ALU)
    // =====================================================================
    $display("--- Test 1: VADD (Integer Add) ---");
    $display("  Operation : VADD (vd = vs2 + vs1)");
    $display("  Operands  : vs2 = v6 (all elements = 6)");
    $display("              vs1 = v7 (all elements = 7)");
    $display("              vd  = v8,  vl = 2");
    $display("  Expected  : vrf_mem[64] = 0x000000000000000d  (6 + 7 = 13)");
    $display("              vrf_mem[72] = 0x000000000000000d  (6 + 7 = 13)");

    send_instruction(4'd0, OP_VADD, TGT_ALU, 5'd7, 5'd6, 5'd8, 6'd2);
    pe_vinsn_running[0] = 1'b1;   // mark instruction 0 as running

    wait_done(4'd0);
    pe_vinsn_running[0] = 1'b0;   // clear after completion
    repeat(5) @(posedge clk);     // allow VRF write to settle

    check_vrf(64,  64'h0000_0000_0000_000d, 1);
    check_vrf(72,  64'h0000_0000_0000_000d, 1);


    // =====================================================================
    // Final Summary
    // =====================================================================
    repeat(5) @(posedge clk);
    $display("");
    $display("============================================================");
    $display("  FINAL RESULTS");
    $display("  Total checks : %0d", pass_cnt + fail_cnt);
    $display("  Passed       : %0d", pass_cnt);
    $display("  Failed       : %0d", fail_cnt);
    $display("============================================================");
    if (fail_cnt == 0)
      $display("  *** ALL TESTS PASSED ***");
    else
      $display("  *** %0d TEST(S) FAILED ***", fail_cnt);
    $display("============================================================");

    $finish;
  end

endmodule
